"""What a factory flash must erase on a LaunchCore internal-flash board.

Shared by every board's build.py: LaunchCore keeps this canonical copy, and
each board repository carries the same file as cmake/launchcore_flash_layout.py
(a board test checks it against the pinned LaunchCore). It reads only
Bootloader/board_config.h and builds programmer arguments; it never runs one.

Why: the bootloader picks the metadata record with the highest sequence. A
factory image writes a sequence-1 record to metadata0, so a record an earlier
firmware left in metadata1 (any sequence above 1) wins over it and names an
image that is no longer in the slot. A factory flash therefore erases both
metadata pages (and, unless the user keeps it, the persistent store) before
writing; the factory image itself also covers metadata1 with 0xFF
(tools/mkfactory.py --metadata1-base), so a programmer that only erases what
it writes clears it as well. An application-only flash erases neither
metadata page: the bootloader adopts a valid new image in Slot A as a pending
trial (docs/boot_flow.md).

Page numbers are global flash page/sector indices from the flash base
((address - flash base) / page size). STM32CubeProgrammer's `-e` numbers
pages that way on single-bank parts (G4) and continues bank 2 after bank 1 on
dual-bank parts (U5: 8 KiB pages 0-255 over 2 MiB; H5: 8 KiB sectors), as long
as the banks are not swapped (SWAP_BANK=0, the default).
"""
from __future__ import annotations

import re
from dataclasses import dataclass
from pathlib import Path
from typing import Iterable, Optional


class LayoutError(ValueError):
    """board_config.h does not describe a usable metadata/persist layout."""


_DEFINE = r"(?m)^#define\s+([A-Za-z0-9_]*{suffix})\s+(0x[0-9A-Fa-f]+|[0-9]+)[uU]?[lL]?\s*(?:/\*.*\*/\s*)?$"


def board_define(text: str, suffix: str) -> Optional[int]:
    """The one `#define <PREFIX>suffix <number>` in board_config.h, or None."""
    matches = re.findall(_DEFINE.format(suffix=re.escape(suffix)), text)
    names = {name for name, _ in matches}
    if len(names) > 1:
        raise LayoutError(f"more than one board_config.h macro ends in {suffix}: {', '.join(sorted(names))}")
    return int(matches[0][1], 0) if matches else None


def _required(text: str, suffix: str) -> int:
    value = board_define(text, suffix)
    if value is None:
        raise LayoutError(f"board_config.h has no macro ending in {suffix}")
    return value


@dataclass(frozen=True)
class EraseRegion:
    """A whole number of flash pages to erase before a factory write."""
    base: int
    size: int
    label: str
    page_size: int
    flash_base: int

    @property
    def end(self) -> int:
        return self.base + self.size

    @property
    def pages(self) -> range:
        first = (self.base - self.flash_base) // self.page_size
        return range(first, first + self.size // self.page_size)

    def describe(self) -> str:
        return (f"{self.label} 0x{self.base:08X}-0x{self.end - 1:08X} "
                f"({self.size // 1024} KiB, pages {self.pages.start}-{self.pages.stop - 1})")


@dataclass(frozen=True)
class FlashLayout:
    flash_base: int
    page_size: int
    metadata0_base: int
    metadata1_base: int
    metadata_size: int
    persist_base: int
    persist_size: int

    @classmethod
    def from_text(cls, text: str) -> "FlashLayout":
        page = board_define(text, "FLASH_ERASE_SIZE") or board_define(text, "INTERNAL_SECTOR_BYTES")
        if page is None:
            raise LayoutError("board_config.h has no LAUNCHCORE_FLASH_ERASE_SIZE (or *_INTERNAL_SECTOR_BYTES)")
        layout = cls(
            flash_base=_required(text, "INTERNAL_FLASH_BASE"),
            page_size=page,
            metadata0_base=_required(text, "METADATA0_BASE"),
            metadata1_base=_required(text, "METADATA1_BASE"),
            metadata_size=board_define(text, "METADATA_BYTES") or page,
            persist_base=_required(text, "PERSIST_BASE"),
            persist_size=_required(text, "PERSIST_SIZE"),
        )
        layout.check()
        return layout

    @classmethod
    def from_board(cls, repo_root: Path) -> "FlashLayout":
        path = Path(repo_root) / "Bootloader" / "board_config.h"
        try:
            return cls.from_text(path.read_text(encoding="utf-8"))
        except OSError as error:
            raise LayoutError(f"cannot read {path}: {error}") from error

    def check(self) -> None:
        regions = [("metadata0", self.metadata0_base, self.metadata_size),
                   ("metadata1", self.metadata1_base, self.metadata_size),
                   ("persistent store", self.persist_base, self.persist_size)]
        for name, base, size in regions:
            if size <= 0 or base < self.flash_base or (base - self.flash_base) % self.page_size or \
                    size % self.page_size:
                raise LayoutError(f"the {name} region 0x{base:08X}+0x{size:X} is not whole flash pages "
                                  f"(page 0x{self.page_size:X}): check board_config.h")
        ordered = sorted(regions, key=lambda r: r[1])
        for (left, base, size), (right, next_base, _) in zip(ordered, ordered[1:]):
            if base + size > next_base:
                raise LayoutError(f"the {left} and {right} regions overlap in board_config.h")

    def region(self, label: str, base: int, size: int) -> EraseRegion:
        return EraseRegion(base, size, label, self.page_size, self.flash_base)

    @property
    def metadata_regions(self) -> list[EraseRegion]:
        return [self.region("LaunchCore metadata0", self.metadata0_base, self.metadata_size),
                self.region("LaunchCore metadata1", self.metadata1_base, self.metadata_size)]

    @property
    def persist_region(self) -> EraseRegion:
        return self.region("persistent store", self.persist_base, self.persist_size)

    def factory_erase(self, erase_persist: bool) -> list[EraseRegion]:
        """Both metadata pages, plus the persistent store when selected, with
        adjacent regions merged (one programmer erase each)."""
        regions = self.metadata_regions + ([self.persist_region] if erase_persist else [])
        return merge(regions)


def merge(regions: Iterable[EraseRegion]) -> list[EraseRegion]:
    merged: list[EraseRegion] = []
    for region in sorted(regions, key=lambda r: r.base):
        if merged and merged[-1].end == region.base:
            last = merged.pop()
            region = EraseRegion(last.base, last.size + region.size, f"{last.label} + {region.label}",
                                 last.page_size, last.flash_base)
        merged.append(region)
    return merged


# ---------------------------------------------------------------------------
# Programmer arguments (a list of regions; empty = erase nothing)
# ---------------------------------------------------------------------------

def stm32prog_erase_args(regions: Iterable[EraseRegion]) -> list[str]:
    """STM32_Programmer_CLI `-e <page> ...` (before `-w`)."""
    pages = [str(page) for region in regions for page in region.pages]
    return ["-e", *pages] if pages else []


def st_flash_erase_commands(regions: Iterable[EraseRegion], exe: str = "st-flash") -> list[list[str]]:
    """st-flash 1.8+ `erase <address> <size>`, one per region."""
    return [[exe, "erase", f"0x{region.base:08x}", str(region.size)] for region in regions]


def openocd_erase_commands(regions: Iterable[EraseRegion]) -> list[str]:
    """OpenOCD `-c` commands (after `init; reset halt`)."""
    return [f"flash erase_address 0x{region.base:08x} 0x{region.size:x}" for region in regions]


def jlink_erase_commands(regions: Iterable[EraseRegion]) -> list[str]:
    """J-Link Commander script lines (`Erase <start> <end>`; end exclusive)."""
    return [f"Erase 0x{region.base:08X} 0x{region.end:08X}" for region in regions]


def image_covers(image_size: int, image_address: int, regions: Iterable[EraseRegion]) -> bool:
    """True when a flat image written at image_address covers every region, so
    a programmer that erases what it writes clears them (dfu-util, GDB)."""
    end = image_address + image_size
    return all(image_address <= region.base and region.end <= end for region in regions)
