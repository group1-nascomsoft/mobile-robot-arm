#pragma once
/*
  geometry.h  -  turns "where is the red blob and how wide is it" into real distances
  measured from the gripper MOUTH, not from the lens.
*/
#include <math.h>

struct GeoParams {
  float focalPx;          // focal length in pixels; 0 = not calibrated
  float targetWidthMm;    // real width of the target
  float mouthXmm;
  float mouthYmm;
  float mouthZmm;
};

struct GeoResult {
  bool  valid;            // false if not calibrated or the blob is too small to trust
  float distMm;           // lens to target, along the line of sight
  float exMm, eyMm, ezMm; // target minus mouth
  float exPm, eyPm;       // the same sideways errors as thousandths of the half-frame (the S3's units)
  float refPx, refPy;     // where the mouth centre appears in the image at the target's depth
  float pxPerMm;          // image scale at the target's depth
};

// Configured with your gripper-mouth measurements: 11.0 cm X, 3.5 cm Y, 7.5 cm Z hold point
static const GeoParams DEFAULT_GRIPPER_GEO = {
  /* focalPx       */ 0.0f,     // calibrate via focalFromKnown(widthPx, knownDistMm, targetWidthMm)
  /* targetWidthMm */ 0.0f,     // real target width in mm (< 53.0 mm max jaw opening)
  /* mouthXmm      */ 110.0f,   // 11.0 cm X offset (adjust sign if left of lens axis in image)
  /* mouthYmm      */ 35.0f,    // 3.5 cm Y offset (adjust sign if above lens axis in image)
  /* mouthZmm      */ 75.0f     // 7.5 cm target hold distance from lens along sightline
};

inline GeoResult computeGeometry(const GeoParams &p, float cx, float cy, float widthPx, int frameW, int frameH) {
  GeoResult r = {};
  if (p.focalPx <= 1.0f || widthPx < 4.0f || p.targetWidthMm <= 1.0f) return r;

  float D  = p.focalPx * p.targetWidthMm / widthPx;       // distance from the lens
  float xt = (cx - frameW / 2.0f) * D / p.focalPx;        // target position relative to the lens axis
  float yt = (cy - frameH / 2.0f) * D / p.focalPx;

  r.valid   = true;
  r.distMm  = D;
  r.exMm    = xt - p.mouthXmm;
  r.eyMm    = yt - p.mouthYmm;
  r.ezMm    = D - p.mouthZmm;
  r.pxPerMm = p.focalPx / D;
  r.exPm    = r.exMm * r.pxPerMm / (frameW / 2.0f) * 1000.0f;
  r.eyPm    = r.eyMm * r.pxPerMm / (frameH / 2.0f) * 1000.0f;
  r.refPx   = frameW / 2.0f + p.mouthXmm * r.pxPerMm;
  r.refPy   = frameH / 2.0f + p.mouthYmm * r.pxPerMm;
  return r;
}

// One-point calibration: the target (real width targetWidthMm) is held at a measured distance
inline float focalFromKnown(float widthPx, float knownDistMm, float targetWidthMm) {
  return (targetWidthMm > 0.0f) ? widthPx * knownDistMm / targetWidthMm : 0.0f;
}

// ---------------------------------------------------------------------------------------------
// Where should the car stop?
// The mouth point appears at (refPx, refPy) in the image. Because the mouth sits to the side of
// the lens, that point slides toward the edge of the frame as the target gets closer, and leaves
// the frame below visMm. The camera cannot guide the car any closer than that, so the stop
// distance is the hold distance mouthZ, but never closer than visMm.
// ---------------------------------------------------------------------------------------------
struct GraspPlan {
  float visMm;    // nearest lens-to-target distance at which the mouth point is still inside the frame
  float stopMm;   // distance at which the car should stop (>= mouthZmm)
};

inline GraspPlan computeGraspPlan(const GeoParams &p, int frameW, int frameH, float edgeMarginPx) {
  GraspPlan g = {0.0f, p.mouthZmm};
  float halfW = frameW / 2.0f - edgeMarginPx;
  float halfH = frameH / 2.0f - edgeMarginPx;
  if (p.focalPx <= 1.0f || halfW < 1.0f || halfH < 1.0f) return g;
  float visX = fabsf(p.mouthXmm) * p.focalPx / halfW;
  float visY = fabsf(p.mouthYmm) * p.focalPx / halfH;
  g.visMm  = (visX > visY) ? visX : visY;
  g.stopMm = (p.mouthZmm > g.visMm) ? p.mouthZmm : g.visMm;
  return g;
}

// Size ratio in percent the way the S3 understands it: 100 = target is at the stop distance.
// Apparent area grows with 1/D^2.
inline float ratioPctFromDistance(float stopMm, float distMm) {
  if (distMm < 1.0f) return 0.0f;
  float k = stopMm / distMm;
  return 100.0f * k * k;
}
