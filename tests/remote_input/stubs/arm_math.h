#include <math.h>
#define PI 3.14159265358979323846f
static inline float arm_sin_f32(float x) { return sinf(x); }
static inline int arm_sqrt_f32(float x, float *out) { *out = x < 0 ? 0 : sqrtf(x); return x < 0 ? -1 : 0; }
