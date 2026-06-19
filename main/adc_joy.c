/**
 * @file adc_joy.c
 * @brief 2-axis ADC joystick using IDF v6 adc_oneshot + curve-fitting cal.
 *
 * At init, the physical centre voltage is sampled 16× and averaged to
 * compensate for module-to-module offset variation.
 */
#include "adc_joy.h"
#include "app_config.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_log.h"

static const char *TAG = "joy";

static adc_oneshot_unit_handle_t s_hdl;
static adc_cali_handle_t         s_cali_vx, s_cali_vy;
static int                       s_ctr_mv_vx, s_ctr_mv_vy;

static esp_err_t cali_init(adc_unit_t unit, adc_channel_t ch,
                            adc_cali_handle_t *out)
{
    adc_cali_curve_fitting_config_t c = {
        .unit_id  = unit, .chan = ch,
        .atten    = JS_ADC_ATTEN,
        .bitwidth = JS_ADC_BITWIDTH,
    };
    return adc_cali_create_scheme_curve_fitting(&c, out);
}

static int read_mv(adc_channel_t ch, adc_cali_handle_t cal)
{
    int raw, mv;
    adc_oneshot_read(s_hdl, ch, &raw);
    adc_cali_raw_to_voltage(cal, raw, &mv);
    return mv;
}

static float mv_to_norm(int mv, int ctr)
{
    float v = (float)(mv - ctr) / (float)ctr;
    if (v >  1.0f) { v =  1.0f; }
    if (v < -1.0f) { v = -1.0f; }
    if (v > -JS_DEADZONE && v < JS_DEADZONE) { v = 0.0f; }
    return v;
}

esp_err_t adc_joy_init(void)
{
    adc_oneshot_unit_init_cfg_t uc = { .unit_id = JS_VX_ADC_UNIT };
    ESP_ERROR_CHECK(adc_oneshot_new_unit(&uc, &s_hdl));

    adc_oneshot_chan_cfg_t cc = {.atten=JS_ADC_ATTEN, .bitwidth=JS_ADC_BITWIDTH};
    ESP_ERROR_CHECK(adc_oneshot_config_channel(s_hdl, JS_VX_ADC_CHAN, &cc));
    ESP_ERROR_CHECK(adc_oneshot_config_channel(s_hdl, JS_VY_ADC_CHAN, &cc));

    ESP_ERROR_CHECK(cali_init(JS_VX_ADC_UNIT, JS_VX_ADC_CHAN, &s_cali_vx));
    ESP_ERROR_CHECK(cali_init(JS_VY_ADC_UNIT, JS_VY_ADC_CHAN, &s_cali_vy));

    /* Sample centre offset */
    long sum_vx = 0, sum_vy = 0;
    for (int i = 0; i < 16; i++) {
        sum_vx += read_mv(JS_VX_ADC_CHAN, s_cali_vx);
        sum_vy += read_mv(JS_VY_ADC_CHAN, s_cali_vy);
    }
    s_ctr_mv_vx = (int)(sum_vx / 16);
    s_ctr_mv_vy = (int)(sum_vy / 16);

    ESP_LOGI(TAG, "joystick init OK  ctr_vx=%dmV ctr_vy=%dmV", s_ctr_mv_vx, s_ctr_mv_vy);
    return ESP_OK;
}

void adc_joy_read(joy_data_t *out)
{
    out->vx = mv_to_norm(read_mv(JS_VX_ADC_CHAN, s_cali_vx), s_ctr_mv_vx);
    out->vy = mv_to_norm(read_mv(JS_VY_ADC_CHAN, s_cali_vy), s_ctr_mv_vy);
}
