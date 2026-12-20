// Local game adapter. The reference state machine owns the two linkages and belts.
// GKD_Control owns the four wheel efforts, including during the automatic sequence.
#include <algorithm>
#include <array>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <string>

#include "controller.hpp"
#include "heavy.hpp"
#include "robot_model.hpp"

namespace
{
    using heavy::Stage;
    thread_local std::string message;
    constexpr std::array<const char*, 4> wheel_names = { "front_spin_left",
                                                         "front_spin_right",
                                                         "rear_spin_left",
                                                         "rear_spin_right" };
    constexpr double sign[] = { -1., 1., -1., 1. };

    int lookup(const mjModel* m, mjtObj kind, const char* name) {
        int i = mj_name2id(m, kind, name);
        if (i < 0)
            throw std::runtime_error(std::string("Missing scene element ") + name);
        return i;
    }

    int period(double seconds, double dt) {
        const int steps = std::lround(seconds / dt);
        if (steps < 1 || std::abs(steps * dt - seconds) > 1e-10)
            throw std::runtime_error("Incompatible control clocks");
        return steps;
    }

    struct Game
    {
        heavy::RobotModel robot;
        heavy::Controller stages;
        std::unique_ptr<HeavyController, decltype(&heavy_destroy)> drive{ heavy_create(nullptr),
                                                                          heavy_destroy };
        mjModel* m = robot.model();
        mjData* d = robot.data();
        int wheel_period = period(heavy_layout().timestep_s, m->opt.timestep);
        int stage_period = period(heavy::ControlTime, m->opt.timestep);
        int rail = lookup(m, mjOBJ_GEOM, "rail_1");
        int motor[4]{}, dof[4]{};
        int steps = 0;
        bool rear_first = false, reversed = false, hit_rail = false;
        double max_gap = 0, landed = -1;
        HeavyDrive target{};
        double measured[4]{}, effort[4]{};

        Game(const char* xml, heavy::ControlSettings settings) : robot(xml), stages(settings) {
            if (!drive || std::abs(heavy_layout().radius_m - heavy::WheelRadius) > 1e-9)
                throw std::runtime_error("GKD Heavy wheel configuration mismatch");
            for (int i = 0; i < 4; ++i) {
                motor[i] = lookup(m, mjOBJ_ACTUATOR, wheel_names[i]);
                dof[i] = m->jnt_dofadr[lookup(m, mjOBJ_JOINT, wheel_names[i])];
            }
            reset();
        }
        void reset() {
            robot.reset(true);
            stages.reset(true);
            heavy_input(drive.get(), nullptr);
            steps = 0;
            rear_first = reversed = hit_rail = false;
            max_gap = 0;
            landed = -1;
            target = {};
            std::fill_n(measured, 4, 0.);
            std::fill_n(effort, 4, 0.);
            int id = lookup(m, mjOBJ_NUMERIC, "ready");
            if (m->numeric_size[id] != 8)
                throw std::runtime_error("Eight arm angles required");
            for (int i = 0; i < 8; ++i) {
                const std::string name =
                    std::string(i < 4 ? "L_J" : "R_J") + std::to_string(i % 4 + 1);
                double angle = m->numeric_data[m->numeric_adr[id] + i];
                d->qpos[m->jnt_qposadr[lookup(m, mjOBJ_JOINT, name.c_str())]] = angle;
                d->ctrl[lookup(m, mjOBJ_ACTUATOR, name.c_str())] = angle;
            }
            mj_forward(m, d);
        }
        void step() {
            if (steps % stage_period == 0)
                stages.update(robot.feedback(), robot.geometry());
            auto cmd = stages.command(d->time);
            if (steps % wheel_period == 0) {
                target = heavy_velocity(drive.get(), 0, cmd.wheel_speed * heavy::WheelRadius, 0);
                for (int i = 0; i < 4; ++i)
                    measured[i] = sign[i] * d->qvel[dof[i]] * heavy::WheelRadius;
                if (!heavy_step(drive.get(), measured, effort))
                    throw std::runtime_error("GKD feedback invalid");
            }
            // Disable the reference velocity servo. Keep MuJoCo's per-wheel force limits.
            cmd.wheels_enabled = false;
            robot.apply(cmd);
            for (int i = 0; i < 4; ++i) {
                m->actuator_gainprm[mjNGAIN * motor[i]] = 1.;
                d->ctrl[motor[i]] = sign[i] * heavy::WheelRadius * effort[i];
            }
            robot.step();
            ++steps;
            for (int k = 0; k < d->ncon; ++k) {
                const auto& c = d->contact[k];
                hit_rail |= c.geom[0] == rail || c.geom[1] == rail;
            }
            const auto f = robot.feedback();
            max_gap = std::max(max_gap, f.closure_error);
            if (!std::isfinite(f.z) || f.closure_error > .002)
                throw std::runtime_error("Linkage constraint error");
            if (stages.descending()) {
                rear_first |= f.wheel_floor_contact[1] > 2 && f.wheel_floor_contact[3] > 2 &&
                              f.front_step_contact[0] > 2 && f.front_step_contact[1] > 2;
                if (!reversed && stages.stage() == Stage::LowerFront && f.track_contact > 2)
                    reversed = robot.belt_speed(0) < -.02 && robot.belt_speed(1) < -.02;
            }
            if (stages.stage() == Stage::DescendComplete && landed < 0)
                landed = d->time;
        }
        void sample(double* out) {
            auto f = robot.feedback();
            const double values[] = { d->time,
                                      double(stages.stage()),
                                      f.pitch,
                                      f.roll,
                                      f.front_z,
                                      f.rear_z,
                                      robot.belt_speed(1),
                                      robot.belt_speed(0),
                                      max_gap,
                                      double(rear_first),
                                      double(reversed),
                                      double(hit_rail),
                                      mj_getTotalmass(m),
                                      landed,
                                      double((steps + wheel_period - 1) / wheel_period),
                                      f.track_contact };
            out = std::copy_n(values, 16, out);
            out = std::copy_n(target.wheel_rad_s, 4, out);
            out = std::copy_n(measured, 4, out);
            out = std::copy_n(effort, 4, out);
            out = std::copy_n(d->qpos, m->nq, out);
            out = std::copy_n(d->qvel, m->nv, out);
            out = std::copy_n(d->sensordata, m->nsensordata, out);
            std::copy_n(d->actuator_force, m->nu, out);
        }
    };
}  // namespace
extern "C" const char* stairs_error() {
    return message.c_str();
}
extern "C" Game* stairs_new(const char* xml, double track, double approach) {
    try {
        heavy::ControlSettings settings;
        settings.track_speed = track;
        settings.approach_wheel_speed = approach;
        return new Game(xml, settings);
    } catch (const std::exception& e) {
        message = e.what();
        return nullptr;
    }
}
extern "C" void stairs_delete(Game* game) {
    delete game;
}
extern "C" int stairs_advance(Game* game, int n, double* out, int size) {
    try {
        const auto m = game->m;
        if (size != 28 + m->nq + m->nv + m->nsensordata + m->nu)
            throw std::runtime_error("Invalid simulation buffer");
        if (n == -1)
            game->reset();
        if (n == -2)
            game->stages.start_descent(game->robot.feedback());
        const auto stage = game->stages.stage();
        for (int k = 0; k < n && stage != Stage::Complete && stage != Stage::Failed; ++k) {
            game->step();
            if (game->stages.stage() != stage)
                break;
        }
        game->sample(out);
        return 1;
    } catch (const std::exception& e) {
        message = e.what();
        return 0;
    }
}
