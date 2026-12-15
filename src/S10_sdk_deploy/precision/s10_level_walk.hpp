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
    static constexpr double period = 1.24, swing = .30, start = .60;
    static constexpr double wheel = .081, link = .18, front = .2277, hip = .0574;
    static constexpr double rim = .0779 + .045891 + .0185; // Outer edge of a cambered wheel
    static constexpr double x0 = -.022, mid = .0288, width = .0964;
    static constexpr double weight = 18.987425 * 9.81;
    static double ease(double x) {
        const double s = std::clamp(x, 0., 1.);
        return s*s*s*(10. + s*(-15. + 6.*s));
    }
    // A small empirical left/right gain trim for the asymmetric chassis.
    static double lateral_speed(double v) { return v >= 0. ? .96*v : v; }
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
    void begin(const State& st, const Triple& c, const Targets& from) {
        parked_ = false;
        active_ = true;
        stepping_ = needs_steps(c);
        speed_ = from_ = plan_ = c;
        lift_id_ = -1;
        heading_ = st.rpy[2];
        initial_ = from;
        time_ = clock_ = dt/2;
        nudge_ = -.012 * std::clamp(c[1]/.05, 0., 1.);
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
            feet_[i].bias = std::clamp((.029 - .5*(y+other) - nudge_) /
                            std::max(.09, .5*std::abs(y-other)), -.29, .29);
        }
    }

    // The controller can finish an airborne pair on release, but cannot start
    // another one. Park the phase at the midpoint of four-wheel support.
    void advance(const Triple& c) {
        time_ += dt;
        if (needs_steps(c)) {
            if (parked_ && clock_ > start + 1.74*period) {
                // After a pause, stand on the diagonal nearest the COM.
                for (auto& foot : feet_) {
                    foot.anchor += foot.stroke;
                    foot.stroke = 0.;
                }
                const double da = (feet_[0].anchor+feet_[3].anchor)*.5+nudge_-mid;
                const double db = (feet_[1].anchor+feet_[2].anchor)*.5+nudge_-mid;
                const bool swing_a = std::abs(db) <= std::abs(da);
                const double phase = (swing_a ? 2. : 2.5) - (.5-swing)/2;
                clock_ = start + period*phase;
                for (int i=0; i<4; ++i)
                    feet_[i].cycle = static_cast<int>(phase - ((i==0||i==3)?0.:.5));
                speed_[1] = std::clamp(4.5*(swing_a ? db : da),-.045,.045);
                from_ = plan_ = speed_;
                lift_id_ = -1;
            }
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

    Targets generate(const State& st) {
        const double u = stepping_ ? (clock_-start)/period : -.4;
        const double prep = ease(time_/.51), cruise = ease((time_-.26)/.30);
        const double vx = ease(time_/.18)*speed_[0];
        const double turn = cruise*speed_[2];
        const double vy = lateral_speed(speed_[1]);
        const double blend = ease(time_/.18);
        const double yaw = std::clamp(95.*wrap(heading_-st.rpy[2]) +
                                      22.*(turn-st.gyro[2]), -6., 6.);
        heading_ = wrap(heading_ + dt*turn);
        std::array<double,4> load{};
        double pressure_y = 0.;
        Targets result{};
        for (int i = 0; i < 4; ++i) {
            auto& leg = feet_[i];
            const int j = 4*i;
            const double f = i < 2 ? 1. : -1., side = i%2 ? -1. : 1.;
            const double phase = u - (f*side > 0. ? 0. : .5);
            const double p = phase - std::floor(phase);
            const double first = prep * (1.-ease(phase/swing));
            // Static trim fitted in the stock MJCF to balance the two
            // diagonal pairs during rolling. No measured torques are used.
            const double share = !stepping_ ? (.5-.046*f*side*prep) :
                                 (u < -(.5-swing)/2 ? .5 : transfer(p));
            load[i] = .5*share*(1.+side*(.125*(1.-prep)+1.30*first*leg.bias));

            // Integrate the desired contact displacement during stance. The
            // swing stroke is fixed at liftoff, even on a velocity reversal.
            const double lateral = vy + speed_[2]*f*(front+x0);
            const double rate = cruise*lateral;
            if (phase >= 0. && leg.cycle != static_cast<int>(phase)) {
                leg.cycle = static_cast<int>(phase);
                leg.anchor += leg.stroke;
                const double target = mid + side*(leg.cycle ? width : .146);
                const double upcoming = lateral_speed(plan_[1]) + plan_[2]*f*(front+x0);
                // Integrate to the middle of the next single-support interval.
                // The symmetric double-support ramp has mean (old+new)/2.
                leg.stroke = target - leg.anchor - nudge_ +
                    period*((.25+.5*swing)*lateral+.25*upcoming) + rate*(dt/2-p*period);
            }
            const double y = leg.anchor + prep*nudge_ - rate*dt/2 +
                                  (phase >= 0. ? leg.stroke*ease(p/swing) : 0.);
            leg.anchor -= rate*dt;
            pressure_y += load[i] * y;
            const double x = leg.x*(1.-prep) + prep*f*x0 -
                (stepping_ ? f*side*(front+x0)*first*leg.bias : 0.);
            const double lift = phase >= 0. && p < swing ?
                std::pow(std::max(0.,std::sin(pi*p/swing)),3.4) : 0.;
            const double height = .419 + .024*ease((u-1.25)/.48) -
                                  (phase < 1. ? .0197 : .0172)*lift;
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
            const double roll_x = (.9/.63)*link*(std::cos(a)*va+std::cos(a+k)*vb);
            result.velocity[j+3] = -(vx-turn*y+roll_x)/wheel - vb + side*.095*yaw;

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
        const double ff = weight*.92*(pressure_y-mid)*ease((u-.5)/.42);
        const double roll = std::clamp(ff-2.42*st.gyro[0],-8.,8.);
        for (int i = 0; i < 4; ++i)
            result.position[4*i] += load[i]*(roll + (i<2 ? 2.30 : -2.30)*yaw)/80.;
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
            reset();
            inhibit_ = 40;
            return false;
        }
        if (inhibit_) { --inhibit_; return false; }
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
            if (!small(cmd) || (!needs_steps(cmd) && std::abs(cmd[0]) <= .002) ||
                !ready(st)) return false;
            begin(st,cmd,stock);
        } else if (!stepping_ && needs_steps(cmd)) {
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
