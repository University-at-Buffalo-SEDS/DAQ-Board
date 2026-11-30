# SEDSnet source selection

All normal CMake/build.py configurations track SEDSnet `main`. Each configure
attempts to fetch main (15-second network timeout), prints the exact commit,
and keeps a build-local source copy. Board schema and embedded preparation are
applied before Cargo runs. Older prepared copies remain intact.

If fetching fails, configuration uses the last successfully selected source,
then an existing FetchContent checkout or repo-local `third_party/SEDSnet` /
`SEDSnet` copy. It reports the fallback path and revision. A first build with
neither internet nor local sources fails with an actionable message.

Transient fetch failures (timeouts, DNS/TLS/connection errors) are retried
three times with backoff (15 s, then 30 s timeouts; 2 s and 4 s pauses); a
wrong URL or missing branch falls back immediately. A timed-out fetch has its
whole Git process tree killed. Before each attempt the selector repairs its
own build-local cache (`_deps/sedsnet-<ref>`): it recreates an `upstream.git`
that is not a repository or holds nothing fetched, and removes Git lock files
(`shallow.lock`, ...) older than the running configure. Only validated paths
inside that cache are removed, and concurrent configures of one build directory
are serialised. An interrupted download therefore no longer requires deleting
the build directory by hand. Earlier fetched revisions in the cache also serve
as on-disk fallbacks.

Use `-DSEDSNET_OFFLINE=ON` to skip the fetch deliberately. Standard FetchContent
disconnected options are also honored. Offline selection never modifies the
cache; if it holds no usable source the error names what is wrong with it. `-DFETCHCONTENT_SOURCE_DIR_SEDSNET=/path`
selects a local source explicitly; the build does not fetch or reset it, but
still applies board preparation. Keep separate prepared copies for each board.

This fallback covers SEDSnet source retrieval. Offline builds also require the
other firmware dependencies, Rust crates and toolchains already on disk.
Reconfiguring (including through build.py) checks main; a bare incremental
`cmake --build` does not poll the network unless it triggers reconfiguration.
