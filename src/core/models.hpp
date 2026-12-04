/* -------------------------------------------------------------------------- */
/*                                   Models                                   */
/* -------------------------------------------------------------------------- */
// Approximations for various physical phenomena.
/* -------------------------------------------------------------------------- */
#include <math.h>

/* ----------------------------- Air Properties ----------------------------- */
struct AirProperties {
    const float gamma = 1.401f;
    const float r = 287.05f;
    float density;
    float pressure;
    float temperature;
    float speed_of_sound;
};
AirProperties troposphere_air_properties(float h) {
    AirProperties output;
    output.density = 1.225f * powf(1.0f - 0.0000225576956446f * h, 4.25580352933f);
    output.pressure = 101325.0f * powf(1.0f - 0.0000225576956446f * h, 5.25580352933f);
    output.speed_of_sound = sqrtf(output.gamma * output.pressure / output.density);
    output.temperature = output.speed_of_sound * output.speed_of_sound / (output.density * output.gamma);
    return output;
}



/* -------------- Constant-velocity with baro/accel as input 2D KF ------------- */
// Assumes Q matrix values are related to dt * s (where s is a tuning parameter)
// This follows a discrete white noise for acceleration model that would assume constant velocity
// with acceleration white noise at standard deviation s.
struct lkf2 {
    mat2 q;
    mat2 r;
    mat2 p1;
    vec2 x1;
    float dt;

    lkf2(float _s, float _dt, mat2 _r, vec2 _x1) {
        q = mat2(vec2(0.25 * (dt*dt*dt*dt), 0.50 * (dt*dt*dt)), vec2(0.50 * (dt*dt*dt), dt*dt)) * _s;
        r = _r;
        p1 = mat2(1.0);
        x1 = _x1;
        dt = _dt;
    }
    void update(float ae_sensed, float ve_sensed, float xe_sensed) {
        mat2 A = mat2(vec2(1.0, dt), vec2(0.0, 1.0));
        vec2 B = vec2(0.0, ae_sensed*dt);
        vec2 x1m = A*x1 + B;
        mat2 p1m = A*A*p1 + q;
        mat2 k1 = p1m * (p1 + r).inverse();
        vec2 z1 = vec2(xe_sensed, ve_sensed);
        x1 = (mat2(1.0) - k1)*x1m + k1*z1;
        p1 = (mat2(1.0) - k1)*p1m;
    }  
};