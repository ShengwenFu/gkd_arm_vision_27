#ifndef IO__SIMULATION_H
#define IO__SIMULATION_H

#include <stddef.h>
#ifdef __cplusplus
extern "C" {
#endif

// No MuJoCo or Python dependencies. Matrices are row-major. Call on one thread per handle.
typedef struct HeavyContext HeavyContext;
typedef struct
{
  int id;  // -1 if missing
  double camera_tag[16];
  double pixels[8];
  double rms;
} HeavyTag;

// Event values follow assembly::Event. Pose matrices are row-major.
typedef struct
{
  int event, dragging, continuous, poles_ok, held, seated;
  double now, frame_time, actual[8], reference[8];
  double depth[2], radial[2], alignment[2], gaps[2], pull[2];
  double lift, seat_error[2], fitted_error[2];
  double camera_in_base[16];
  HeavyTag tags[2];
} HeavyInput;

typedef struct
{
  int accepted, entered, stage, tracking, running, paused, lift_only, checked;
  int frames, valid_frames, settled, has_estimate, retracting, hold, move;
  int attract, grips, seat;  // -1 leaves the actuator unchanged
  int set_receiver;
  double started, next_sample, estimate[4], target[8], receiver;
  const char * error;  // Copy both strings before the next call on this handle.
  const char * warning;
} HeavyOutput;

// Returns 1 while advancing, 0 on completion, -1 on invalid input.
int heavy_advance_reference(
  double reference[8], const double target[8], double max_speed, double dt);
int heavy_control(
  HeavyContext * ctx, const HeavyInput * input, HeavyOutput * output, size_t input_size,
  size_t output_size);
const char * heavy_error(void);
HeavyContext * heavy_create(const char * path, const char * scene_yaml);
void heavy_delete(HeavyContext * ctx);
double heavy_hover(const HeavyContext * ctx);
int heavy_plan(HeavyContext * ctx, const double pickup[4], double durations[7]);
int heavy_sample(HeavyContext * ctx, int stage, double u, const double live[4], double joints[8]);
int heavy_detect(HeavyContext * ctx, const unsigned char * rgb, size_t bytes, HeavyTag tags[2]);
int heavy_locate(
  HeavyContext * ctx, const HeavyTag tags[2], const double camera_in_base[16], double pose[4]);
int heavy_ik(
  HeavyContext * ctx, const double centre[3], double yaw, double pitch, double joints[8]);
#ifdef __cplusplus
}
#endif
#endif
