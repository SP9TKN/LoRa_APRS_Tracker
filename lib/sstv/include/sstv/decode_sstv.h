// Portable DSP shared by embedded and native receive adapters.
#ifndef __SSTV_DECODER_H__
#define __SSTV_DECODER_H__

#include "sstv/half_band_filter2.h"

enum e_mode
{
    martin_m1,
    martin_m2,
    scottie_s1,
    scottie_s2,
    scottie_dx,
    pd_50,
    pd_90,
    pd_120,
    pd_180,
    sc2_60,
    sc2_120,
    sc2_180,
    robot24,
    robot36,
    robot72,
    bw8,
    bw12,
    num_modes
};

enum e_sync_state
{
    detect,
    confirm,
};

enum e_state
{
    detect_sync,
    confirm_sync,
    decode_line,
    wait,
};

struct s_sstv_mode
{
    uint16_t width;
    uint16_t max_height;
    uint32_t samples_per_line;
    uint32_t samples_per_colour_line;
    uint32_t samples_per_colour_gap;
    uint32_t samples_per_pixel;
    uint32_t samples_per_hsync;
};

class c_sstv_decoder
{

  private:
    s_sstv_mode sstv_mode{};
    float m_Fs;
    int32_t m_sync_delay = 0;   // SP9TKN 18.11: m_scale * m_Fs * 1,25 ms (wczesniej liczone co probke w double)
    // SP9TKN 19.11: poprawka polozenia linii (przedsionek / opoznienie wykrycia synchronizacji w torze T-Decka), zmierzona
    // na planszy przez radio z krawedzi 16 stopni szarosci (luminancja, skala pelnego ekranu, rozrzut 0,3-0,4 px):
    // Martin 1,9 px = 0,89 ms, Scottie 0,1 ms, PD 1,5 px = 0,77 ms, Robot 36 ~5,5 px = 1,6 ms (obraz byl przesuniety w prawo)
    int32_t m_xc_martin = 0, m_xc_scottie = 0, m_xc_pd = 0, m_xc_r36 = 0;
    uint32_t m_scale;
    uint32_t sync_counter = 0;
    uint16_t y_pixel = 0;
    uint16_t last_x = 0;
    uint32_t image_sample = 0;
    uint16_t last_sample = 0;
    uint32_t last_hsync_sample = 0;
    uint32_t sample_number = 0;
    uint32_t confirmed_sync_sample = 0;
    e_state state = detect_sync;
    e_sync_state sync_state = detect;
    void sample_to_pixel(uint16_t& x, uint16_t& y, uint8_t& colour, int32_t image_sample);
    uint8_t frequency_to_brightness(uint16_t x);
    uint32_t mean_samples_per_line = 0;
    uint32_t sync_timeout = 0;
    uint32_t confirm_count = 0;
    uint32_t pixel_accumulator = 0;
    uint16_t pixel_n = 0;
    int16_t last_phase = 0;
    uint8_t ssb_phase = 0;
    half_band_filter2 ssb_filter;
    int16_t frequency = 0;
    uint32_t smoothed_sample = 0;
    e_mode decode_mode = martin_m1;
    s_sstv_mode modes[num_modes]{};
    bool m_auto_slant_correction;
    uint32_t m_timeout;

  public:
    c_sstv_decoder(float Fs);
    bool decode(uint16_t sample, uint16_t& line, uint16_t& col, uint8_t& colour, uint8_t& pixel, e_state& debug_state);
    bool decode_iq(int16_t sample_i, int16_t sample_q, uint16_t& pixel_y, uint16_t& pixel_x, uint8_t& pixel_colour, uint8_t& pixel, int16_t& frequency);
    bool decode_audio(int16_t audio, uint16_t& pixel_y, uint16_t& pixel_x, uint8_t& pixel_colour, uint8_t& pixel, int16_t& frequency);
    void set_timeout_seconds(uint8_t timeout);
    void set_auto_slant_correction(bool enable);
    // SP9TKN 18.11: start dekodowania wymuszony z zewnatrz (tryb z naglowka VIS): obraz liczony od synchronizacji
    // linii 0 sprzed samples_since_sync probek (bez wykrywania i potwierdzania 2-3 linii)
    void force_start(e_mode m, uint32_t samples_since_sync);
    e_mode get_mode();
    e_state get_state() const { return state; }
    s_sstv_mode* get_modes();
};

#endif
