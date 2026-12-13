/* Inject completed conversion words at the real driver's queue boundary.
 * Neither the ADC scheduler nor the simulated hardware runs in this test. */
#include "mcp3564r.c"
#include <assert.h>

TIM_TypeDef g_tim2;
uint32_t g_primask;

static uint32_t result_word(unsigned channel, int32_t code)
{
    return ((uint32_t)channel << 28U) | ((uint32_t)code & UINT32_C(0x01ffffff));
}

static void read_result(unsigned channel, int32_t code)
{
    mcp3564r_sample_t sample;
    assert(mcp3564r_get_sample(&sample) == TX_SUCCESS);
    assert(sample.sample_valid);
    assert(sample.channel == channel);
    assert(sample.code == code);
}

static void no_result(void)
{
    mcp3564r_sample_t sample;
    assert(mcp3564r_get_sample(&sample) == TX_SUCCESS);
    assert(!sample.sample_valid);
}

static void channel_and_sign(void)
{
    const int32_t codes[] = {-16777216, -8388608, -1, 0, 1, 8388607, 16777215};
    for (unsigned channel = 0; channel < 16; ++channel) {
        if (channel == DAQ_ACQ_ITEM_TEMPERATURE) continue;
        for (size_t i = 0; i < sizeof(codes) / sizeof(codes[0]); ++i) {
            acq_push(result_word(channel, codes[i]), 0);
            read_result(channel, codes[i]);
            no_result();
        }
    }
}

static void independent_words(void)
{
    /* Raw legs and the native differential result have their own tags. */
    acq_push(result_word(4, 17), 0);
    acq_push(result_word(5, 9), 0);
    read_result(4, 17);
    read_result(5, 9);
    no_result();
    acq_push(result_word(10, -3), 0);
    read_result(10, -3);
    no_result();
}

static void temperature_only(void)
{
    acq_push(result_word(DAQ_ACQ_ITEM_TEMPERATURE, 0), 0);
    no_result();
}

int main(int argc, char **argv)
{
    assert(argc == 2);
    if (!strcmp(argv[1], "channel-and-sign")) channel_and_sign();
    else if (!strcmp(argv[1], "independent-words")) independent_words();
    else if (!strcmp(argv[1], "temperature-only")) temperature_only();
    else return 2;
    return 0;
}
