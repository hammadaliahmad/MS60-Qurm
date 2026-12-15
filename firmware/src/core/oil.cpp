#include "oil.h"

#include <string.h>

namespace ms60 {

float hoodHeight(float pitchDeg, float rollDeg, float wlShift) {
    const float nominal = 0.16f;  // ASSUMED window height above the design waterline
    const float lever = 0.312f;   // window X 573 vs CG X 260.6
    return (nominal + lever * sinf(deg2rad(pitchDeg))) * cosf(deg2rad(rollDeg)) - wlShift;
}

void OilSensor::begin(Board* b) { b_ = b; }

void OilSensor::setEnabled(bool on) {
    enabled_ = on;
    if (!on) { b_->setUvLed(false); ph_ = Ph::Idle; }
}

OilStatus OilSensor::classify(float blue, float red) const {
    // Until a clean-water baseline exists, use bench defaults (ASSUMED counts).
    float bb = nHist_ >= 5 ? baseBlue_ : 200.0f;
    float br = nHist_ >= 5 ? baseRed_ : 100.0f;
    float ratio = blue > 1 ? red / blue : 99;
    if (blue > cfg::OIL_BLUE_THRESH * bb && ratio < cfg::ALGAE_RATIO_MAX) return OilStatus::Suspected;
    if (red > cfg::ALGAE_RED_THRESH * br && ratio >= cfg::ALGAE_RATIO_MAX) return OilStatus::AlgaeBloom;
    return OilStatus::Clean;
}

void OilSensor::tick(uint32_t now, float roll, float pitch) {
    if (!enabled_) return;
    if (!windowStart_) windowStart_ = now;
    uint32_t t = now - cycleStart_;
    switch (ph_) {
        case Ph::Idle:
            if (t < cfg::UV_PERIOD_MS) break;
            cycleStart_ = now;
            gateRoll_ = roll; gatePitch_ = pitch;
            nTotal_++;
            b_->setUvLed(false);
            dark_ = b_->readOptics();        // FW-1: LED-off reading 5 ms before
            ph_ = Ph::Dark;
            break;
        case Ph::Dark:
            if (t < cfg::UV_DARK_LEAD_MS) break;
            b_->setUvLed(true);
            ph_ = Ph::On;
            break;
        case Ph::On: {
            if (t < cfg::UV_DARK_LEAD_MS + cfg::UV_PULSE_MS) break;
            OpticRaw on = b_->readOptics();
            b_->setUvLed(false);
            ph_ = Ph::Idle;
            // FW-1 glint reject; FW-2 motion and height gating.
            float h = hoodHeight(gatePitch_, gateRoll_);
            bool glint = dark_.ch445 > cfg::GLINT_FRACTION * dark_.full_scale ||
                         dark_.ch415 > cfg::GLINT_FRACTION * dark_.full_scale;
            bool level = fabsf(gateRoll_) < cfg::OPTIC_MAX_TILT_DEG && fabsf(gatePitch_) < cfg::OPTIC_MAX_TILT_DEG;
            bool height = h >= cfg::HOOD_MIN_M && h <= cfg::HOOD_MAX_M;
            if (on.valid && dark_.valid && !glint && level && height) {
                float k = (h / cfg::HOOD_REF_M) * (h / cfg::HOOD_REF_M);  // distance squared
                float b415 = fmaxf(0, float(on.ch415) - dark_.ch415) * k;
                float b445 = fmaxf(0, float(on.ch445) - dark_.ch445) * k;
                float r680 = fmaxf(0, float(on.ch680) - dark_.ch680) * k;
                sumBlue_ += 0.5f * (b415 + b445);
                sumB445_ += b445;
                sumRed_ += r680;
                nGood_++;
            }
            break;
        }
    }
    if (now - windowStart_ >= 1000) finishWindow(now);
}

void OilSensor::finishWindow(uint32_t now) {
    windowStart_ = now;
    // A window needs at least half its pulses to pass the gates.
    if (nGood_ >= 5 && nGood_ * 2 >= nTotal_) {
        OilReading r;
        r.valid = true;
        r.blue = sumBlue_ / nGood_;
        r.blue445 = sumB445_ / nGood_;
        r.red = sumRed_ / nGood_;
        r.ratio = r.blue > 1 ? r.red / r.blue : 99;
        r.cls = classify(r.blue, r.red);
        r.ms = now;
        learnBaseline(r, now);
        out_ = r;
        ready_ = true;
    }
    sumBlue_ = sumB445_ = sumRed_ = 0;
    nGood_ = nTotal_ = 0;
}

static float median(const float* v, int n) {
    float t[31];
    memcpy(t, v, n * sizeof(float));
    for (int i = 1; i < n; i++)
        for (int j = i; j > 0 && t[j - 1] > t[j]; j--) { float x = t[j]; t[j] = t[j - 1]; t[j - 1] = x; }
    return t[n / 2];
}

void OilSensor::learnBaseline(const OilReading& r, uint32_t now) {
    if (r.cls != OilStatus::Clean || (lastHistMs_ && now - lastHistMs_ < 60000)) return;
    lastHistMs_ = now;
    histBlue_[headHist_] = r.blue;
    histRed_[headHist_] = r.red;
    headHist_ = (headHist_ + 1) % NB;
    if (nHist_ < NB) nHist_++;
    baseBlue_ = median(histBlue_, nHist_);
    baseRed_ = median(histRed_, nHist_);
    if (!refBlue_ && nHist_ == NB) refBlue_ = baseBlue_;
    // FW-3: > 25 % drift of the clean-water median for 24 h = dirty window.
    if (refBlue_ > 0 && fabsf(baseBlue_ - refBlue_) / refBlue_ > cfg::WINDOW_DRIFT_FRAC) {
        if (!driftSince_) driftSince_ = now;
        if (now - driftSince_ >= cfg::WINDOW_DRIFT_MS) dirty_ = true;
    } else {
        driftSince_ = 0;
        dirty_ = false;
    }
}

bool OilSensor::take(OilReading* r) {
    if (!ready_) return false;
    *r = out_;
    ready_ = false;
    return true;
}

// ------------------------------------------------------------------ alert logic
OilAlertLogic::Decision OilAlertLogic::feed(const OilReading& r, Vec2 pos, uint32_t now) {
    Decision d;
    if (!r.valid) return d;
    if (r.cls == OilStatus::AlgaeBloom) {
        consec_ = 0;
        if (lastRaised_ != OilStatus::AlgaeBloom || now - lastRaiseMs_ > 30UL * 60 * 1000) {
            d.raise = true; d.status = OilStatus::AlgaeBloom; d.confidence = 70;
            lastRaised_ = d.status; lastRaiseMs_ = now;
        }
        return d;
    }
    if (r.cls != OilStatus::Suspected) { consec_ = 0; return d; }

    consec_++;
    // "Repeat on the next pass": a suspected hit within 25 m, at least 10 min ago.
    bool repeat = false;
    for (int i = 0; i < nPast_; i++)
        if (norm(past_[i].p - pos) < 25 && now - past_[i].ms > 10UL * 60 * 1000) repeat = true;

    if (consec_ >= cfg::HIGH_CONF_HITS && repeat) {
        d.status = OilStatus::High;
        d.confidence = 90;
    } else {
        d.status = OilStatus::Suspected;
        d.confidence = uint8_t(40 + 10 * (consec_ > 3 ? 3 : consec_));
    }
    if (consec_ == 1) {
        if (nPast_ < 8) past_[nPast_++] = {pos, now};
        else { memmove(past_, past_ + 1, sizeof(Past) * 7); past_[7] = {pos, now}; }
    }
    // FW-23: a single-boat suspicion goes out at once; raise again only on
    // escalation or after 10 minutes.
    bool escalate = d.status == OilStatus::High && lastRaised_ != OilStatus::High;
    if (escalate || lastRaised_ == OilStatus::Clean || lastRaised_ == OilStatus::AlgaeBloom ||
        now - lastRaiseMs_ > 10UL * 60 * 1000) {
        d.raise = true;
        lastRaised_ = d.status;
        lastRaiseMs_ = now;
    }
    return d;
}

// ------------------------------------------------------------------ drift
void DriftEstimator::add(Vec2 p, uint32_t ms) {
    if (n_ == N) { memmove(p_, p_ + 1, sizeof(Vec2) * (N - 1)); memmove(t_, t_ + 1, sizeof(uint32_t) * (N - 1)); n_--; }
    p_[n_] = p; t_[n_] = ms; n_++;
}

bool DriftEstimator::estimate(float* dir, float* speed) const {
    if (n_ < cfg::DRIFT_MIN_DETECTIONS || t_[n_ - 1] - t_[0] < cfg::DRIFT_MIN_SPAN_MS) return false;
    double mt = 0, mx = 0, my = 0;
    for (int i = 0; i < n_; i++) { mt += (t_[i] - t_[0]) / 1000.0; mx += p_[i].x; my += p_[i].y; }
    mt /= n_; mx /= n_; my /= n_;
    double stt = 0, stx = 0, sty = 0;
    for (int i = 0; i < n_; i++) {
        double dt = (t_[i] - t_[0]) / 1000.0 - mt;
        stt += dt * dt; stx += dt * (p_[i].x - mx); sty += dt * (p_[i].y - my);
    }
    if (stt <= 0) return false;
    Vec2 v{float(stx / stt), float(sty / stt)};
    *dir = bearingOf(v);
    *speed = norm(v);
    return true;
}

}  // namespace ms60
