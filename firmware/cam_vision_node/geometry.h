#pragma once
/*
  geometry.h  -  turns "where is the red blob and how wide is it" into real distances
  measured from the gripper MOUTH, not from the lens.

  Pinhole camera: a target of real width W that looks w pixels wide is at distance D = F * W / w,
  where F is the lens focal length in pixels (found once with the Calibrate button on the debug page).
  A pixel offset (px - cx) at that distance is (px - cx) * D / F millimetres sideways.

  Axes (displayed image, after the camera sketch's flip/mirror settings):
    X: + = right      Y: + = DOWN in the image      Z: + = forward, away from the lens
  The mouth is described by three numbers in these axes, measured from the lens axis:
    mouthXmm, mouthYmm : where the middle of the open jaws sits relative to the lens axis
    mouthZmm           : how far in front of the lens the target CENTRE should be when the gripper closes
  Errors are TARGET minus MOUTH: exMm > 0 means the target is to the right of the mouth,
  eyMm > 0 below it, ezMm > 0 still too far away (the gripper has to move forward).

  Just maths, no hardware: this file is compiled and tested on a PC.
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