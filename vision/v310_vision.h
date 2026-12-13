#ifndef V310_VISION_H
#define V310_VISION_H
#include <stdint.h>
#if defined(_WIN32)
# define V250_API __declspec(dllexport)
#elif defined(__GNUC__) || defined(__clang__)
# define V250_API __attribute__((visibility("default")))
#else
# define V250_API
#endif
typedef struct {int16_t e_mm,psi_mrad,clear_mm;uint8_t support,quality,flags,pad;int16_t wall_mrad;} V310Metric;
V250_API uint32_t v310_ctx_size(void);
V250_API uint32_t v310_abi(void);
V250_API void v310_reset(void *ctx);
V250_API void v310_missed(void *ctx,uint32_t ms);
V250_API int v310_process(void *ctx,const uint8_t *p,uint32_t n,uint32_t ms,V310Metric *out);
V250_API int v250_vision_configure(void *ctx,int finish_enabled,double nose_cm,double pivot_clear_cm,uint32_t pivot_min_ms,int pivot_soft_drop);
#ifndef _WIN32
#undef V250_API
#define V250_API __attribute__((visibility("hidden")))
#endif
enum { V250_LOST, V250_DUAL, V250_SINGLE_LEFT, V250_SINGLE_RIGHT, V250_PIVOT_RIGHT, V250_FINISH=6 };
enum { V250_NV21_BYTES=115200 };
typedef struct v250_observation { double e_cm,theta_deg,front_clear_cm; int32_t mode,confidence; } v250_observation;
typedef struct v250_diagnostics {
    double raw_cap_cm,raw_e_cm,raw_theta_deg;
    int32_t bg_p80,turn_age_ms,exit_count,has_raw_cap,has_raw_lane;
} v250_diagnostics;
V250_API uint32_t v250_vision_abi(void);
V250_API uint32_t v250_vision_context_bytes(void);
V250_API uint32_t v250_vision_observation_bytes(void);
V250_API void v250_vision_reset(void *ctx);
V250_API void v250_vision_missed(void *ctx,uint32_t now_ms);
V250_API int v250_vision_process(void *ctx,const uint8_t *nv21,uint32_t len,uint32_t now_ms,v250_observation *out);
V250_API int v250_vision_diagnostics(const void *ctx,v250_diagnostics *out);
V250_API const char *v250_vision_reason(const void *ctx);

#endif
