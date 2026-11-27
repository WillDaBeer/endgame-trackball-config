#define DT_DRV_COMPAT zmk_behavior_dragscroll_speed

#include <math.h>
#include <stdio.h>
#include <zephyr/device.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

#include <drivers/behavior.h>
#include <dt-bindings/zmk/p2sm.h>
#include <zmk/behavior.h>
#include <zmk/feedback_common/feedback_gpio.h>
#include <zmk_bistable_behavior/bistable.h>
#include <zmk_runtime_config/runtime_config.h>

LOG_MODULE_DECLARE(zmk, CONFIG_ZMK_LOG_LEVEL);

#if DT_HAS_COMPAT_STATUS_OKAY(DT_DRV_COMPAT)

#define SCALER DT_NODELABEL(zip_bistable_scroll_xy_scaler)
#define ZRC_PREFIX DT_PROP(SCALER, zrc_prefix)
#define ZRC_MAX 255

static const uint8_t step_num[] = {1, 3, 1, 3, 2, 3};
static const uint8_t step_den[] = {2, 4, 1, 2, 1, 1};
#define N_STEPS ARRAY_SIZE(step_num)

struct dss_config {
    uint32_t feedback_duration;
};

static uint32_t default_coef(const uint8_t slot) {
    return slot ? DT_PROP_OR(SCALER, default_coef_slot1, DT_PROP(SCALER, default_coef))
                : DT_PROP_OR(SCALER, default_coef_slot0, DT_PROP(SCALER, default_coef));
}

static uint32_t gcd(uint32_t a, uint32_t b) {
    while (b) {
        const uint32_t t = a % b;
        a = b;
        b = t;
    }
    return a;
}

static int closest_step(const float cur, const float def) {
    int idx = 0;
    float best = INFINITY;
    for (int i = 0; i < N_STEPS; i++) {
        const float diff = fabsf(cur - def * step_num[i] / step_den[i]);
        if (diff < best) {
            best = diff;
            idx = i;
        }
    }
    return idx;
}

static int on_dss_pressed(struct zmk_behavior_binding *binding,
                          struct zmk_behavior_binding_event event) {
    const struct device *dev = zmk_behavior_get_binding(binding->behavior_dev);
    const struct dss_config *cfg = dev->config;
    const uint8_t slot = zbs_get_slot() ? 1 : 0;

    char key_mult[40], key_div[40];
    snprintf(key_mult, sizeof(key_mult), "%s/s%u_mult", ZRC_PREFIX, slot);
    snprintf(key_div, sizeof(key_div), "%s/s%u_div", ZRC_PREFIX, slot);
    if (!zrc_exists(key_mult) || !zrc_exists(key_div)) {
        LOG_ERR("Scroll speed params %s / %s not registered", key_mult, key_div);
        return ZMK_BEHAVIOR_OPAQUE;
    }

    const uint32_t def = default_coef(slot);
    const uint32_t def_mult = def >> 16, def_div = def & 0xFFFF;
    const float cur = (float)zrc_get(key_mult) / (float)zrc_get(key_div);
    const int idx = closest_step(cur, (float)def_mult / (float)def_div);
    const int next = CLAMP(idx + ((binding->param1 & P2SM_INC) ? 1 : -1), 0, (int)N_STEPS - 1);

    uint32_t mult = def_mult * step_num[next];
    uint32_t div = def_div * step_den[next];
    const uint32_t g = gcd(mult, div);
    mult /= g;
    div /= g;
    if (mult > ZRC_MAX || div > ZRC_MAX) {
        LOG_ERR("Scroll speed %u/%u out of range", mult, div);
        return ZMK_BEHAVIOR_OPAQUE;
    }

    zrc_set(key_mult, mult);
    zrc_set(key_div, div);
    LOG_INF("Scroll speed slot %u: step %d/%d = %u/%u", slot, next + 1, (int)N_STEPS, mult, div);

    if (cfg->feedback_duration > 0) {
        fbc_trigger(cfg->feedback_duration);
    }
    return ZMK_BEHAVIOR_OPAQUE;
}

static int on_dss_released(struct zmk_behavior_binding *binding,
                           struct zmk_behavior_binding_event event) {
    return ZMK_BEHAVIOR_OPAQUE;
}

#if IS_ENABLED(CONFIG_ZMK_BEHAVIOR_METADATA)
static const struct behavior_parameter_value_metadata dss_param_values[] = {
    {.display_name = "Faster", .type = BEHAVIOR_PARAMETER_VALUE_TYPE_VALUE, .value = P2SM_INC},
    {.display_name = "Slower", .type = BEHAVIOR_PARAMETER_VALUE_TYPE_VALUE, .value = P2SM_DEC},
};

static const struct behavior_parameter_metadata_set dss_param_set = {
    .param1_values = dss_param_values,
    .param1_values_len = ARRAY_SIZE(dss_param_values),
};

static const struct behavior_parameter_metadata dss_metadata = {
    .sets_len = 1,
    .sets = &dss_param_set,
};
#endif

static const struct behavior_driver_api dss_driver_api = {
    .binding_pressed = on_dss_pressed,
    .binding_released = on_dss_released,
#if IS_ENABLED(CONFIG_ZMK_BEHAVIOR_METADATA)
    .parameter_metadata = &dss_metadata,
#endif
};

#define DSS_INST(n)                                                                                \
    static const struct dss_config dss_config_##n = {                                              \
        .feedback_duration = DT_INST_PROP(n, feedback_duration),                                   \
    };                                                                                             \
    BEHAVIOR_DT_INST_DEFINE(n, NULL, NULL, NULL, &dss_config_##n, POST_KERNEL,                     \
                            CONFIG_KERNEL_INIT_PRIORITY_DEFAULT, &dss_driver_api);

DT_INST_FOREACH_STATUS_OKAY(DSS_INST)

#endif
