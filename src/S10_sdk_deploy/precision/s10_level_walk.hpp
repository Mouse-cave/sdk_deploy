// SPDX-License-Identifier: BSD-3-Clause
// Experimental S10 low-speed reference generator. One tick per SDK policy call.
// Inputs are physical velocities, joint state and body IMU only. The simulator's
// world position, base velocity, contact flags and forces are not inputs.
#pragma once
#include <algorithm>
#include <array>
#include <cmath>

namespace s10_precision {

using Triple = std::array<double, 3>;
using Joints = std::array<double, 16>;

struct State {
    Triple rpy, gyro;
    Joints q, dq;
};

struct Targets {
    Joints position{}, velocity{};
};

class LevelWalk {
    static constexpr double dt = .020, pi = 3.141592653589793;
    static constexpr double period = 1.24, swing = .319, start = .60;
    static constexpr double wheel = .081, link = .18, front = .2277, hip = .0574;
    static constexpr double rim = .0779 + .045891 + .0185; // Outer edge of a cambered wheel
    static constexpr double x0 = -.0254, mid = .030, width = .0954;
    static constexpr double weight = 18.987425 * 9.81;
    static double ease(double x) {
        const double s = std::clamp(x, 0., 1.);
        return s*s*s*(10. + s*(-15. + 6.*s));
    }
    // A small empirical left/right gain trim for the asymmetric chassis.
    static double lateral_speed(double v) { return v >= 0. ? .965*v : v; }
    static double wrap(double x) { return std::remainder(x, 2.*pi); }
    static double ramp(double now, double target, double max_change) {
        return now + std::clamp(target - now, -max_change, max_change);
    }
    static double transfer(double u) {
        if (u < swing) return 0.;
        if (u < .5) return ease((u-swing)/(.5-swing));
        if (u < .5+swing) return 1.;
        return 1. - ease((u-swing-.5)/(.5-swing));
    }
    struct Foot {
        double x{}, y{}, bias{}, anchor{}, stroke{};
        int cycle{-1};
    };
    std::array<Foot,4> feet_{};
    Joints previous_{};
    Targets initial_{}, held_{};
    Triple speed_{}, from_{}, plan_{};
    int lift_id_{-1};
    int recover_{}, neutral_{}, outside_{};
    bool lockout_{}, gentle_{};
    Triple previous_command_{};
    int stable_ticks_{}, roll_samples_{};
    double roll_energy_{};
    bool parked_{};
    double time_{}, clock_{}, heading_{}, nudge_{};
    bool active_{}, stepping_{};
    int exit_ticks_{}, inhibit_{};

    static bool small(const Triple& c) {
        // A bound on lateral travel of the fastest of the four wheels.
        return std::abs(c[0]) <= .085 && std::abs(c[2]) <= .115 &&
               std::abs(c[1]) + (front+x0)*std::abs(c[2]) <= .065;
    }
    static bool needs_steps(const Triple& c) {
        return std::abs(c[1]) > .002 || std::abs(c[2]) > .004;
    }
    static bool ready(const State& st) {
        if (std::abs(st.rpy[0]) > .055 || std::abs(st.rpy[1]) > .055) return false;
        for (double v : st.gyro) if (std::abs(v) > .38) return false;
        for (int j = 0; j < 16; j += 4) {
            if (std::abs(st.q[j]) > .15 || std::abs(st.dq[j+3]) > 3. ||
                std::abs(st.q[j+1]) > .62 || std::abs(st.q[j+2]) > 1.05) return false;
        }
        return true;
    }
    // Estimate a small lateral load imbalance from the last unmodified
    // reference, before lifting a wheel. Numerical calibration is specific
    // to this model and the original SDK PD gains. No measured effort or
    // simulator-only information enters the estimate.
    Joints resting_{};
    bool have_rest_{};
    double trim_y_{};

    double rest_offset(const State& st) const {
        if (!have_rest_) return 0.;
        double total = 0., bias = 0.;
        for (int j=0; j<16; j+=4) {
            for (int k=0; k<3; ++k)
                if (std::abs(st.dq[j+k]) >= .060) return 0.;
            const double load = 80.*(resting_[j] - st.q[j]) - 2.*st.dq[j];
            total += std::abs(load);
            bias += load;
        }
        // The nominal sum of abduction torques at rest is about 3.21 Nm.
        // Remove the fitted change under a centred load before shifting
        // the track. Fade very small corrections to zero.
        if (total <= 15. || total >= 21.6 || std::abs(bias-3.207) >= 2.1)
            return 0.;
        const double y = .0076*(bias-3.207) - .0011*(total-18.133);
        return ease((std::abs(y)-.0008)/.0008) * std::clamp(y,-.0087,.0087);
    }

    static bool mostly_lateral(const Triple& c) {
        return std::abs(c[1]) > .2*std::abs(c[2])+std::abs(c[0]);
    }

    void begin(const State& st, const Triple& c, const Targets& from) {
        if (!active_) trim_y_ = mostly_lateral(c) ? rest_offset(st) : 0.;
        have_rest_ = false;
        reset_drive();
        holding_ = false;
        hold_error_ = {};
        roll_energy_ = 0.;
        roll_samples_ = stable_ticks_ = outside_ = 0;
        parked_ = false;
        active_ = true;
        stepping_ = needs_steps(c);
        speed_ = from_ = plan_ = c;
        lift_id_ = -1;
        heading_ = st.rpy[2];
        initial_ = from;
        time_ = clock_ = dt/2;
        nudge_ = -.0092 * std::clamp(c[1]/.05, 0., 1.);
        for (int i = 0; i < 4; ++i) {
            const double side = i%2 ? -1. : 1.;
            const double r = st.q[4*i], a = st.q[4*i+1], b = a + st.q[4*i+2];
            auto& leg = feet_[i];
            leg = Foot{};
            leg.x = link * (std::sin(a)+std::sin(b));
            const double d = link * (std::cos(a)+std::cos(b));
            leg.y = side*(hip + rim*std::cos(r)) - (d+wheel)*std::sin(r);
            leg.anchor = leg.y;
        }
        // One diagonal carries most of the load during initial foot placement.
        // Offset its longitudinal contact line to account for the S10's COM.
        for (int i = 0; i < 4; ++i) {
            const double y = feet_[i].y, other = feet_[3-i].y;
            feet_[i].bias = std::clamp((.029+trim_y_ - .5*(y+other) - nudge_) /
                            std::max(.09, .5*std::abs(y-other)), -.29, .29);
        }
    }

    // The controller can finish an airborne pair on release, but cannot start
    // another one. Park the phase at the midpoint of four-wheel support.
    void advance(const Triple& c) {
        time_ += dt;
        if (needs_steps(c)) {
            parked_ = false;
            clock_ += dt;
        } else {
            const double u = (clock_-start)/period;
            const double next = std::max(0., std::floor(2*u)+1.)/2;
            const double park = start + period*(next-(.5-swing)/2);
            clock_ = ramp(clock_,park,dt);
            parked_ = clock_ == park;
        }
        speed_[0] = ramp(speed_[0], c[0], .012);
        const double u = (clock_-start)/period;
        if (!needs_steps(c) || u < 0.) {
            speed_[1] = ramp(speed_[1], c[1], .010);
            speed_[2] = ramp(speed_[2], c[2], .016);
            from_ = plan_ = speed_;
        } else {
            const int lift = static_cast<int>(2*u);
            if (lift_id_ != lift) {
                lift_id_ = lift;
                from_ = speed_;
                plan_[1] = ramp(from_[1],c[1],0.074);
                plan_[2] = ramp(from_[2],c[2],.090);
            }
            const double alpha = ease((u - .5*lift - swing)/(.5-swing));
            for (int k=1; k<3; ++k) speed_[k] = from_[k]+alpha*(plan_[k]-from_[k]);
        }
    }

    struct RimGaps {
        double lowest, loaded;
    };
    RimGaps rim_gaps(const State& st) const {
        // Heights of the four lowest rim points, in world z relative to the base origin.
        // Only q and IMU are used. Common translation cancels in the difference.
        const double roll=st.rpy[0], pitch=st.rpy[1];
        const double sp=std::sin(pitch), cp=std::cos(pitch);
        std::array<double,4> z{};
        for (int i=0; i<4; ++i) {
            const double f=(i<2 ? 1.:-1.), side=(i%2 ? -1.:1.);
            const double r=roll-st.q[4*i];
            const double a=st.q[4*i+1], b=a+st.q[4*i+2];
            const double x=f*front+link*(std::sin(a)+std::sin(b));
            const double d=link*(std::cos(a)+std::cos(b));
            const double axis=cp*std::sin(r);
            const double up=-sp*x+cp*(side*hip*std::sin(roll)-d*std::cos(r))+
                            side*(rim-.0185)*axis;
            z[i]=up-wheel*std::sqrt(std::max(0.,1.-axis*axis))-.0185*std::abs(axis);
        }
        // Two wheels that belong to the same loaded diagonal should be
        // almost coplanar. Disregard this signal during weight transfer.
        const double u = (clock_ - start) / period;
        const double fraction = transfer(u - std::floor(u));
        const double gap = std::max(fraction > .82 ? std::abs(z[0]-z[3]) : 0.,
                                    1.-fraction > .82 ? std::abs(z[1]-z[2]) : 0.);
        std::sort(z.begin(),z.end());
        return {z[1]-z[0],gap};
    }

    bool should_yield(const State& st, const Triple& cmd) {
        const auto gap = rim_gaps(st);
        const bool lateral = mostly_lateral(cmd);
        // Allow a small difference between loaded wheels in a sideways
        // step. Keep the separate attitude and gyro tests unchanged.
        const double lowest_limit = lateral ? .0031 : .00196;
        const double loaded_limit = lateral ? .0034 : .00255;
        outside_ = std::clamp(outside_ + (gap.lowest > lowest_limit ? 1 : -1), 0, 9);
        // Only compare tilt trends under a settled command. The early
        // rolling motion provides a per-start reference on the nominal model.
        if (time_ > .94 && time_ < 2.10) {
            roll_energy_ += st.rpy[0]*st.rpy[0];
            ++roll_samples_;
        }
        const double rms = std::sqrt(roll_energy_/std::max(1, roll_samples_));
        const double margin = std::clamp(46.*(rms-.0106), 0., .068);
        const double tilt = std::max(std::abs(st.rpy[0]+.078*st.gyro[0]),
                                     std::abs(st.rpy[1]+.078*st.gyro[1]));
        const bool outward = std::abs(st.gyro[0]) > .010 && st.gyro[0]*st.rpy[0] >= 0.;
        const bool alarm = lateral && outward && tilt > .04+margin;
        const bool stable = stable_ticks_*dt > 2.42 && time_ > 2.42;
        if (outside_ < 2 && !(stable && (gap.loaded > loaded_limit || alarm))) return false;
        gentle_ = tilt < .026 && std::abs(st.gyro[0]) < .34 && gap.loaded < .003;
        return true;
    }

    void handoff(const State& st, Targets& stock) {
        // Re-evaluate the stock target every tick. Preserve the initial
        // measured angles on the twelve leg joints, not a virtual foothold.
        const int duration = gentle_ ? 12 : 26;
        const double t = static_cast<double>(recover_)/duration;
        const double linear = gentle_ ? .78 : .90;
        const double w = t*linear + ease(t)*(1.-linear);
        stock = mix(held_,stock,w);
        speed_[2] = ramp(speed_[2],0.,.016);
        const double turn = ease((time_+recover_*dt-.338)/.285)*speed_[2];
        heading_ = wrap(heading_ + dt*turn);
        const double align = std::clamp(8.*wrap(heading_-st.rpy[2])-st.gyro[2],-2.,2.);
        for (int j=0; j<4; ++j)
            stock.velocity[4*j+3] += (j%2 ? -1.:1.)*w*(1.-w)*4.*align;
        if (++recover_ > duration) { reset(); lockout_=true; }
    }

    using Four = std::array<double,4>;
    struct Step {
        double phase, p, first;
    };
    static Step progress(int i, double u, double prep) {
        const double phase = u - ((i==0 || i==3) ? 0. : .5);
        return {phase, phase - std::floor(phase), prep*(1.-ease(phase/swing))};
    }

    // Small asymmetric cross-axis trims fitted in the nominal MJCF.
    static double lateral(const Triple& v) {
        return lateral_speed(v[1]) + (v[2]>=0. ? -.024 : .018)*v[2];
    }

    // Plan in pairs. Expand narrow target spans gradually, transferring most
    // of the adjustment to the less loaded side. Distances are in metres.
    static void separate(Four& y, const Four& load) {
        constexpr double span = .163, soft = .00121;
        for (int i=0; i<4; i+=2) {
            const double x = span - (y[i]-y[i+1]);
            const double correction = std::abs(x)<soft ?
                (x+soft)*(x+soft)/(4.*soft) : std::max(0.,x);
            const double share = load[i+1]/std::max(1e-6,load[i]+load[i+1]);
            const double left = .5+.831*(share-.5);
            y[i] += left*correction;
            y[i+1] -= (1.-left)*correction;
        }
    }

    // Extra local correction from measured joint angles. Project opposing
    // lower-leg cylinders onto body y, then predict closure over 28.8 ms.
    // This approximates the MJCF collision shapes, not a contact guarantee.
    static void clearance(const State& st, const Four& load, Targets& result) {
        for (int i=0; i<4; i+=2) {
            double gap=0., closing=0.;
            for (int k=0; k<2; ++k) {
                const int j=4*(i+k);
                const double s=(k==0 ? 1. : -1.);
                const double r=st.q[j], a=st.q[j+1], b=a+st.q[j+2];
                const double dr=st.dq[j], da=st.dq[j+1], db=da+st.dq[j+2];
                const double d=link*(std::cos(a)+std::cos(b));
                const double dd=-link*(std::sin(a)*da+std::sin(b)*db);
                const double y=std::sin(r), c=std::cos(r);
                gap+=hip+.0549*c-s*d*y-.040*std::abs(y);
                closing+=.0549*y*dr+s*(dd*y+d*c*dr)+.04*std::copysign(1.,y)*c*dr;
            }
            const double anticipate=std::clamp(.0288*closing,-.0022,.025);
            const double adjust=std::clamp(5.45*(.00997-gap+anticipate),0.,.123);
            const double left=load[i+1]/std::max(1.e-7,load[i]+load[i+1]);
            const double bias=.307*(2.*left-1.);
            result.position[4*i]     -= (1.+bias)*adjust;
            result.position[4*(i+1)] += (1.-bias)*adjust;
            result.velocity[4*i]     -= (1.+bias)*5.72*adjust;
            result.velocity[4*(i+1)] += (1.-bias)*5.72*adjust;
        }
    }

    void placement(double u, double prep, double cruise, Four& y, Four& load) {
        const double track = stepping_ ? x0 : -.022;
        for (int i=0; i<4; ++i) {
            auto& leg = feet_[i];
            const double f=i<2 ? 1. : -1., side=i%2 ? -1. : 1.;
            const auto [phase,p,first] = progress(i,u,prep);
            const double share = !stepping_ ? (.5-.049*f*side*prep) :
                                 (u < -(.5-swing)/2 ? .5 : transfer(p));
            load[i] = .5*share*(1.+side*(.125*(1.-prep)+(stepping_ ? 1. : 1.3)*first*leg.bias));

            // Integrate the desired contact displacement during stance. A
            // reversal can only set the next stroke, never the current one.
            const double v = lateral(speed_) + speed_[2]*f*(front+track);
            const double rate = cruise*v;
            if (phase >= 0. && leg.cycle != static_cast<int>(phase)) {
                leg.cycle = static_cast<int>(phase);
                leg.anchor += leg.stroke;
                const double next = lateral(plan_) + plan_[2]*f*(front+track);
                const double pad = .132*std::max(0.,-next) + .348*std::max(0.,std::abs(next)-.048)
                                   + .14*std::abs(next-v);
                const double bias = leg.cycle==0 ? .0026 : leg.cycle==1 ? .0015 : 0.;
                const double target = mid + trim_y_ + side*(leg.cycle ? width+pad : .1225)
                    + bias*std::clamp(v/.05,-1.,1.) + side*(leg.cycle==1 ? .0004 : 0.);
                leg.stroke = target - leg.anchor - nudge_ +
                    period*((.25+.5*swing)*v+.25*next) + rate*(dt/2-p*period);
            }
            const double trim=stepping_ ? 0. : ease((time_-.08)/3.4)*(.002*side+.017);
            y[i] = leg.anchor + prep*nudge_ + trim - rate*dt/2 +
                   (phase >= 0. ? leg.stroke*ease(p/swing) : 0.);
            leg.anchor -= rate*dt;
        }
        if (stepping_) separate(y,load);
    }

    // A bounded, leaky correction at rest. An interrupted attempt to
    // roll over a small lip should not carry a drive bias into the stop.
    Four hold_error_{};
    bool holding_{};
    void hold(const State& st, Targets& target) {
        if (stepping_ || exit_ticks_ || !small(previous_command_) ||
            std::abs(previous_command_[0])>.002 || time_<.70) {
            holding_ = false;
            hold_error_ = {};
            return;
        }
        if (!holding_) {
            holding_ = true;
            hold_error_ = {};
            return;
        }
        double mean = 0.;
        for (int i=0; i<4; ++i) {
            const int j = 4*i+3;
            const double err = std::clamp(target.velocity[j] - st.dq[j], -2.5, 2.5);
            hold_error_[i] = std::clamp(.998*hold_error_[i] + 18.*dt*err, -1.1, 1.1);
            mean += .25*hold_error_[i];
        }
        for (int i=0; i<4; ++i)
            target.velocity[4*i+3] += mean + .95*(hold_error_[i]-mean);
    }

    // A sustained rolling deficit may be a small edge or an immovable
    // obstacle. Allow a short, bounded response. A longer interval is
    // reserved for measurable motion or pitch change. Decay the response
    // without relying on a ground-truth speed or a contact sensor.
    double drive_bias_{}, deficit_{}, corrected_{}, rise_{}, credit_{}, drive_dir_{};
    int roll_run_{}, age_{}, rearm_{}, cooling_{}, limit_{};
    void reset_drive() {
        drive_bias_ = deficit_ = corrected_ = rise_ = credit_ = drive_dir_ = 0.;
        roll_run_ = age_ = rearm_ = cooling_ = limit_ = 0;
    }

    void roll_tracking(const State& st, Targets& target) {
        const double v = speed_[0];
        const double sign = std::copysign(1.,v);
        const double magnitude = std::abs(v)/wheel;
        if (stepping_ || exit_ticks_ || time_<.7 || std::abs(v)<.020 ||
            !small(previous_command_) || std::abs(previous_command_[0]-v)>.002 ||
            std::abs(st.rpy[0])>.052 || std::abs(st.rpy[1])>.093 ||
            std::abs(st.gyro[0])>.34 || std::abs(st.gyro[1])>.34 ||
            std::abs(st.gyro[2])>.28) {
            reset_drive();
            return;
        }
        if (drive_dir_*sign<0.) reset_drive();
        drive_dir_ = sign;
        double achieved = 0., estimate = 0.;
        for (int j=3; j<16; j+=4) {
            const double rate = -sign*st.dq[j];
            const double a = st.q[j-2], b = a+st.q[j-1];
            const double va = st.dq[j-2], vb = va+st.dq[j-1];
            const double side = j==3 || j==11 ? 1. : -1.;
            const double turn = side*(hip+rim)*st.gyro[2];
            const double extra = -wheel*vb - link*(std::cos(a)*va + std::cos(b)*vb)
                                 + .42*st.gyro[1] + turn;
            estimate += .25*std::clamp(rate+sign*extra/wheel,-.4*magnitude,2.*magnitude);
            achieved += .25*std::clamp(rate,-.2*magnitude,1.6*magnitude);
        }
        corrected_ += .6*(estimate-corrected_);
        deficit_ += .24*((magnitude-achieved)-deficit_);
        if (roll_run_<16) { ++roll_run_; return; }
        if (age_>0) {
            if (deficit_<.07*magnitude && achieved>.8*magnitude) {
                if (++rearm_>=20) { reset_drive(); return; }
            } else rearm_ = 0;
        }
        if (age_==0 && deficit_<.25*magnitude) return;
        rise_ += .21*(-sign*st.rpy[1]-rise_);
        credit_ = std::min(105.,credit_+std::clamp((corrected_/magnitude-.065)*1.65,0.,1.));
        if (rise_>.014) limit_ = 185;
        limit_ = std::max(limit_,static_cast<int>(70.+std::min(50.,credit_*.48)));
        if (age_<250) ++age_;
        if (age_>=limit_ || std::abs(st.rpy[1])>.048 || cooling_)
            cooling_ = std::min(100,cooling_+1);
        const double ceiling = std::min(1.136,1.9*magnitude);
        const double e = deficit_-.09*magnitude;
        drive_bias_ = std::clamp(drive_bias_+dt*(e>0. ? 3.3 : 10.)*e,0.,ceiling);
        const double fade = 1.-ease(cooling_/34.);
        const double damp = 1.-ease((corrected_/magnitude-.52)/(1.16-.52));
        const double relax = .9*magnitude*ease((cooling_-34.)/40.)
            * ease((deficit_/magnitude-.42)/.34) * ease((corrected_/magnitude+.4)/.33)
            * (1.-ease((std::abs(st.rpy[1])-.022)/.025));
        const double nudge = sign*(drive_bias_*fade*damp-relax);
        for (int j=3; j<16; j+=4) target.velocity[j] -= nudge;
    }

    Targets generate(const State& st) {
        const double u = stepping_ ? (clock_-start)/period : -.4;
        const double prep = ease(time_/(stepping_ ? .53 : .51));
        const double cruise = ease((time_-(stepping_ ? .338 : .26))/(stepping_ ? .285 : .3));
        const double blend = ease(time_/.18);
        const double vx = blend*(speed_[0] + (speed_[1]>=0. ? .014 : .017)*speed_[1]
                                          + (speed_[2]>=0. ? .010 : -.0)*speed_[2]);
        const double turn = cruise*speed_[2];
        const double yaw = std::clamp(95.*wrap(heading_-st.rpy[2]) +
                                      22.*(turn-st.gyro[2]), -6., 6.);
        heading_ = wrap(heading_ + dt*turn);

        Four planned{}, load{};
        placement(u,prep,cruise,planned,load);
        double pressure_y=0.;
        Targets result{};
        for (int i=0; i<4; ++i) {
            const auto& leg=feet_[i];
            const int j=4*i;
            const double f=i<2 ? 1. : -1., side=i%2 ? -1. : 1.;
            const auto [phase,p,first] = progress(i,u,prep);
            const double y=planned[i];
            pressure_y += load[i]*y;

            // First placement spans more lateral travel. Peak earlier and
            // touch down sooner than on the subsequent, shorter strokes.
            double x, height;
            if (stepping_) {
                const bool early=phase<1.;
                const double span=std::clamp((p/swing)/(early ? 1.-.0662 : 1.),0.,1.);
                const double bend=span+.31*span*(1.-span);
                const bool airborne=phase>=0. && p<swing;
                const double theta=early ? pi*bend : pi*p/swing;
                const double lift=airborne ?
                    std::pow(std::max(0.,std::sin(theta)),2.4+(early ? -.44 : 0.)) : 0.;
                x = leg.x*(1.-prep) + prep*f*x0 - prep*side*.0086 - side*f*prep*.0011
                    - f*side*(front+x0)*first*(leg.bias*.79)*(1.-f*.7) - first*f*.0056
                    + f*lift*(early ? .009 : .0043) + (early ? f*lift*(.00551*(2.*span-1.)) : 0.);
                // Per-leg clearance trim fitted to the loaded MJCF. Blend with
                // the command during a change of direction, never use world pose.
                const double skew = std::clamp((speed_[2]-speed_[1])/.05,0.,1.);
                const double trim = .0025*skew - .00035*f + .00014*side - .00006*side*f;
                const double rise = early ? .0129 : .01149 + (phase<2. ? -.0031 : trim);
                height = .4204 + .0253*ease((u-.445)/.25) - rise*lift + .0018*prep*first;
            } else {
                x = leg.x*(1.-prep) + prep*(i<2 ? -.005 : .011);
                height = .004*prep + .419;
            }
            // Closed-form leg IK including the wheel's bottom contact point.
            const double lateral_arm = y - side*hip;
            const double d = std::sqrt(height*height + lateral_arm*lateral_arm - rim*rim) - wheel;
            const double r = std::asin(side*rim/std::hypot(height,lateral_arm)) -
                             std::atan2(lateral_arm,height);
            const double k = f*2.*std::acos(std::min(.9998,std::hypot(d,x)/(2*link)));
            const double a = std::atan2(x,d) - k/2;
            const Triple q{r,a,k};
            for (int n = 0; n < 3; ++n) {
                const double dq = time_ > dt ? (q[n]-previous_[j+n])/dt : 0.;
                result.velocity[j+n] = .63*dq;
                previous_[j+n] = q[n];
            }
            // Cancel spin from knee and hip articulation, including rolling
            // the supporting wheel to change its fore-aft position.
            const double va = result.velocity[j+1], vb = va + result.velocity[j+2];
            const double roll_x = ((stepping_ ? 1.14 : .9)/.63)*link*(std::cos(a)*va+std::cos(a+k)*vb);
            double spin = -(vx-turn*y+roll_x)/wheel - vb*(stepping_ ? 1.16 : 1.)
                         + side*(stepping_ ? .023 : .095)*yaw;
            if (stepping_) {
                const double measured=st.dq[j+3];
                if (phase>=0. && p<swing) {
                    const double flight=std::min(1.,2.*std::sin(pi*p/swing));
                    spin += (measured-spin)*flight*.60;
                }
                spin *= 1.+(.925-1.)*ease((u-.54)/.5);
                const double early=1.-ease((u-.89)/.43);
                const double factor=.556*early+.65*(1.-early);
                spin=measured+factor*std::clamp(spin-measured,-10.,10.);
            }
            result.velocity[j+3]=spin;

            // Approximate gravity moments from the official MJCF link masses.
            // Use position offsets with the stock 80 Nm/rad PD gains. No
            // feed-forward command is sent through the DDS torque channel.
            const double cs = std::cos(r), sn = std::sin(r);
            const double foot_y = .125485*side*cs - d*sn;
            const double knee_y = .091404*side*cs - (link*std::cos(a)+.156308*std::cos(a+k))*sn;
            const double thigh_y = .096339*side*cs - .129675*std::cos(a)*sn;
            const double my = .6274*.0235*side*cs + .88587*thigh_y + .64028*knee_y + .58795*foot_y;
            const double d1 = link*std::sin(a);
            const double mx = .88587*.72*d1 + .64028*(d1+.86838*(x-d1)) + .58795*x;
            const double mk = (.64028*.86838+.58795)*(x-d1);
            const double normal = weight*load[i];
            result.position[j] = r + (normal*lateral_arm-9.81*my)/80.;
            result.position[j+1] = a + cs*(9.81*mx-normal*x)/80.;
            result.position[j+2] = k + cs*(9.81*mk-normal*(x-d1))/80.;
        }
        const double ff = weight*(stepping_ ? .896 : .92)*(pressure_y-(stepping_ ? mid+trim_y_ : .0288))
                          *ease((u-.5)/.42);
        const double roll = std::clamp(ff-2.42*st.gyro[0],-8.,8.);
        for (int i=0; i<4; ++i)
            result.position[4*i] += load[i]*(roll + (i<2 ? 2.30 : -2.30)*yaw)/80.;
        if (stepping_) clearance(st,load,result);
        roll_tracking(st,result);
        hold(st,result);
        return mix(initial_,result,blend);
    }

    static Targets mix(const Targets& a, const Targets& b, double w) {
        Targets out;
        for (int j=0; j<16; ++j) {
            out.position[j] = (1.-w)*a.position[j]+w*b.position[j];
            out.velocity[j] = (1.-w)*a.velocity[j]+w*b.velocity[j];
        }
        return out;
    }

public:
    void reset() { *this = LevelWalk{}; }
    // Return false to pass the original ONNX command through unchanged.
    bool tick(const State& st, Triple cmd, Targets& stock) {
        const auto valid = [](const auto& v) {
            return std::all_of(v.begin(),v.end(),[](double x){return std::isfinite(x);});
        };
        if (!valid(cmd) || !valid(st.rpy) || !valid(st.gyro) || !valid(st.q) || !valid(st.dq)) {
            reset();
            return false;
        }
        // A sub-threshold signal must not accumulate displacement while parked.
        if (!needs_steps(cmd)) cmd[1] = cmd[2] = 0.;
        if (std::abs(cmd[0]) <= .002) cmd[0] = 0.;
        const bool tilt = std::abs(st.rpy[0]) > .12 || std::abs(st.rpy[1]) > .12 ||
                          std::abs(st.gyro[0]) > 1.6 || std::abs(st.gyro[1]) > 1.6;
        if (tilt) {
            const bool armed = active_ || exit_ticks_ || recover_ || lockout_;
            reset();
            lockout_ = armed;
            inhibit_ = 40;
            return false;
        }
        if (inhibit_) { --inhibit_; return false; }
        // A non-level handoff latches until 20 consecutive neutral commands.
        if (lockout_) {
            if (needs_steps(cmd) || std::abs(cmd[0])>.002) neutral_=0;
            else if (++neutral_>=20) reset();
            return false;
        }
        if (!active_ || !needs_steps(cmd) ||
            std::abs(cmd[1]-previous_command_[1]) > .002 ||
            std::abs(cmd[2]-previous_command_[2]) > .004 ||
            std::abs(cmd[0]-previous_command_[0]) > .002) {
            stable_ticks_ = 0;
        } else {
            stable_ticks_ = std::min(stable_ticks_+1,300);
        }
        previous_command_ = cmd;
        if (active_ && stepping_ && small(cmd) && time_ > .62 && should_yield(st,cmd)) {
            recover_ = 1;
            active_ = false;
            for (int j=0; j<16; ++j)
                if (j%4 != 3) held_.position[j] = st.q[j];
        }
        if (recover_) {
            handoff(st,stock);
            return true;
        }
        if (active_ && !small(cmd)) {
            exit_ticks_ = 1;
            active_ = false;
        }
        if (exit_ticks_) {
            advance(Triple{std::clamp(cmd[0],-.34,.34),0.,0.});
            held_ = generate(st);
            const double w = ease((exit_ticks_-7)/38.);
            stock = mix(held_,stock,w);
            if (std::abs(cmd[2]) < .005) {
                const double align = std::clamp(8.*wrap(heading_-st.rpy[2])-st.gyro[2],-2.,2.);
                for (int j=0; j<4; ++j) stock.velocity[4*j+3] += (j%2 ? -1.:1.)*w*(1.-w)*4.*align;
            }
            if (++exit_ticks_ > 45) { reset(); inhibit_ = 20; }
            return true;
        }
        if (!active_) {
            if (!needs_steps(cmd) && std::abs(cmd[0]) <= .002) {
                resting_ = stock.position;
                have_rest_ = true;
                return false;
            }
            if (!small(cmd) || !ready(st)) {
                have_rest_ = false;
                return false;
            }
            begin(st,cmd,stock);
        } else if (needs_steps(cmd) &&
                   (!stepping_ || (parked_ && clock_ > start + 1.74*period))) {
            // Reconstruct anchors from actual leg angles after a settled
            // pause. Do not reuse the previous support pair's old phase.
            begin(st,cmd,held_);
        } else {
            advance(cmd);
        }
        held_ = generate(st);
        stock = held_;
        return true;
    }
};
} // namespace s10_precision
