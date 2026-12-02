#include "Track.hpp"

#include <chrono>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <sstream>

#include "global/Config.hpp"

#include "function/function.hpp"

namespace {

const char *stateName(const int state) {
    switch (state) {
        case 0:
            return "LOST";
        case 1:
            return "DROP";
        case 2:
            return "FOUND";
        default:
            return "UNKNOWN";
    }
}

void printTerminalData(const char *state,
                       const LightInfo *light,
                       const cv::Point2d *aim,
                       const float yaw_error,
                       const CarData &car_data,
                       const int command,
                       const double found_frame,
                       const double drop_frame) {
    static auto last_print = std::chrono::steady_clock::now() - std::chrono::milliseconds(100);
    const auto now = std::chrono::steady_clock::now();
    if (now - last_print < std::chrono::milliseconds(100)) {
        return;
    }
    last_print = now;

    std::ostringstream output;
    output << std::fixed << std::setprecision(2)
           << "[vision] state=" << state;
    if (light != nullptr && aim != nullptr) {
        output << " center=(" << light->center_point.x << "," << light->center_point.y << ")"
               << " aim=(" << aim->x << "," << aim->y << ")"
               << " score=" << light->score;
    } else {
        output << " center=(none) aim=(none) score=(none)";
    }
    output << " yaw_error=" << yaw_error
           << " number=" << static_cast<int>(car_data.number)
           << " mode=" << static_cast<int>(car_data.mode)
           << " status=" << static_cast<int>(car_data.status)
           << " dune=" << static_cast<int>(car_data.dune)
           << " found=" << found_frame
           << " drop=" << drop_frame
           << " command=" << command;
    std::cout << output.str() << std::endl;
}

}  // namespace

Track::Track(SerialPort &sp, const char *mode) : sp_(sp), mode_(mode) {
    J_TRACK.config_["ktrack"]["path"] >> this->path_;

    this->config_.open(this->path_, cv::FileStorage::READ);

    this->last_image_timestamp_ = function::getNowTimestamp();
    this->target_.state = LOST;

    cv::namedWindow("track", cv::WINDOW_NORMAL);
    cv::moveWindow("track", 1180, 0);
    cv::resizeWindow("track", cv::Size(300, 768));
}


void Track::track(LfStack<ImageInfo> &image_info_stack) {
    auto opt = image_info_stack.pop();

    while(!opt.has_value()) {
        opt = image_info_stack.pop();
    }

    if (this->mode_ == "debug") {
        J_TRACK.updateJson();
    }

    this->updateTimeInterval(opt.value().timestamp);
    this->chooseTarget(opt.value());
}

void Track::updateTimeInterval(const foxglove::Time &image_timestamp) {
    this->image_time_interval_ = function::timestampMinus(image_timestamp, this->last_image_timestamp_) / 1e3;
    this->last_image_timestamp_ = image_timestamp;
}


void Track::reset() {
    this->target_.vec.clear();
    this->target_.drop_frame = 0.;
    this->target_.found_frame = 0.;
    this->target_.state = LOST;

    this->cache_.lights.clear();

    this->init_filter_ = false;
}

void Track::insertTargetVec(
        std::deque<LightInfo> &vec,
        const LightInfo &light,
        const size_t &size) {
    if (vec.size() > size) {
        vec.pop_front();
    }
    
    vec.push_back(light);
}

auto Track::frameLimit(const double &frame, const double &plus, const double &limit) -> double {
    return frame < limit ? frame + plus : limit;
}

void Track::updateState() {
    if (!this->cache_.lights.empty() && this->target_.state == LOST) {
        this->target_.drop_frame = 0.;
        this->target_.found_frame = Track::frameLimit(
                this->target_.found_frame,
                this->image_time_interval_,
                (double) J_TRACK.config_["selection"]["limit_found_frame"]);
        if (this->target_.found_frame >= (double) J_TRACK.config_["selection"]["min_found_frame"]) {
                this->target_.state = FOUND;
                double max_score = 0.;
                LightInfo max_score_light;
                for (const auto &light : this->cache_.lights) {
                    if (light.score > max_score) {
                        max_score = light.score;
                        max_score_light = light;
                    }
                }
                Track::insertTargetVec(
                        this->target_.vec,
                        max_score_light,
                        5);
        }
    } else if (this->target_.state != LOST) {
        if (!this->cache_.lights.empty()) {

            LightInfo target_light;
            auto min_distance = DBL_MAX;
            LightInfo target_light_back = this->target_.vec.back();
            for (auto &light : this->cache_.lights) {
                double distance = cv::norm(target_light_back.center_point - light.center_point);
                if (distance < min_distance) {
                    min_distance = distance;
                    target_light = light;
                }
            }

            if (min_distance <= (double)J_TRACK.config_["selection"]["max_target_jump_px"]) {
                this->target_.state = FOUND;
                this->target_.drop_frame = 0.;
                this->target_.found_frame = Track::frameLimit(
                        this->target_.found_frame,
                        this->image_time_interval_,
                        (double) J_TRACK.config_["selection"]["limit_found_frame"]);
                Track::insertTargetVec(
                        this->target_.vec,
                        target_light,
                        5);
            } else {
                this->target_.state = DROP;
                this->target_.found_frame = 0.;
                this->target_.drop_frame = Track::frameLimit(
                        this->target_.drop_frame,
                        this->image_time_interval_,
                        (double) J_TRACK.config_["selection"]["limit_drop_frame"]);
            }
        } else {
            this->target_.state = DROP;
            this->target_.found_frame = 0.;
            this->target_.drop_frame = Track::frameLimit(
                    this->target_.drop_frame,
                    this->image_time_interval_,
                    (double) J_TRACK.config_["selection"]["limit_drop_frame"]);
        }
    } else if (this->cache_.lights.empty()) {
        this->target_.found_frame = 0.0;
        this->target_.drop_frame = 0.0;
    }

    if (this->target_.drop_frame >= (double) J_TRACK.config_["selection"]["max_drop_frame"]) {
        std::cout << "drop frame too much, reset." << std::endl;
        this->reset();
    }
}

void Track::chooseTarget(ImageInfo &image_info) {
    this->cache_ = std::move(image_info);
    this->updateState();

    if (g_manual_aim.manual_mode.load()) {
        const std::uint64_t event_id = g_manual_aim.event_id.load();
        if (event_id != this->manual_event_seen_) {
            this->manual_event_seen_ = event_id;
            const double manual_x = g_manual_aim.target_x.load();
            this->vd_.yaw_error = g_manual_aim.yaw_error_px.load();
            this->vd_.target_status = g_manual_aim.enabled.load() ? 1 : 0;

            LightInfo manual_light;
            manual_light.center_point = cv::Point2d(manual_x, g_manual_aim.target_y.load());
            manual_light.score = 1.0;
            cv::Point2d manual_aim = manual_light.center_point;
            printTerminalData(
                    g_manual_aim.enabled.load() ? "MANUAL" : "MANUAL_STOP",
                    g_manual_aim.enabled.load() ? &manual_light : nullptr,
                    g_manual_aim.enabled.load() ? &manual_aim : nullptr,
                    this->vd_.yaw_error,
                    this->cache_.cd,
                    g_manual_aim.enabled.load() ? 2 : 0,
                    0.0,
                    0.0);
            this->sp_.send(this->vd_);
        }
        return;
    }

    if (this->target_.state == FOUND) {
        this->updateVisionData();
    } else {
        this->vd_.yaw_error = 0.;
        this->vd_.target_status = 0;
        printTerminalData(
                stateName(this->target_.state),
                nullptr,
                nullptr,
                this->vd_.yaw_error,
                this->cache_.cd,
                0,
                this->target_.found_frame,
                this->target_.drop_frame);
        if (this->auto_command_active_) {
            this->sp_.send(this->vd_);
            this->auto_command_active_ = false;
        }
    }
}

auto Track::filter(const cv::Point2d &point, const double &dt) -> cv::Point2d {
    return {
            this->filter_x_.filter(point.x, dt),
            this->filter_y_.filter(point.y, dt)};
}

void Track::updateVisionData() {
    cv::Point2d aim;
    if (!this->init_filter_) {
        this->init_filter_ = true;
        this->filter_x_.setParameter(
                this->target_.vec.back().center_point.x,
                0.,
                (double) J_TRACK.config_["euro"]["min_cut_off"],
                (double) J_TRACK.config_["euro"]["beta"],
                (double) J_TRACK.config_["euro"]["d_cut_off"]);
        this->filter_y_.setParameter(
                this->target_.vec.back().center_point.y,
                0.,
                (double) J_TRACK.config_["euro"]["min_cut_off"],
                (double) J_TRACK.config_["euro"]["beta"],
                (double) J_TRACK.config_["euro"]["d_cut_off"]);
        aim = this->target_.vec.back().center_point;
    } else {
        aim = this->filter(this->target_.vec.back().center_point, this->image_time_interval_);
    }

    auto &vec = this->target_.vec.back();
    this->vd_.target_status = 1;

    if (this->direct_start_mode_) {
        if (!this->origin_initialized_) {
            this->origin_x_ = vec.center_point.x;
            this->origin_initialized_ = true;
            std::cout << "Direct start mode: origin initialized at x = " << this->origin_x_ << std::endl;
        }
        this->vd_.yaw_error = static_cast<float>(vec.center_point.x - this->origin_x_);
    } else {
        if (this->cache_.cd.number < 1 && !this->cache_.cd.mode) {
            this->config_.release();
            this->config_.open(this->path_, cv::FileStorage::WRITE);
            this->config_ << "begin" << vec.center_point.x;
            this->config_.release();
            this->config_.open(this->path_, cv::FileStorage::READ);
        }
        std::string choice;
        J_TRACK.config_["choice"] >> choice;
        this->vd_.yaw_error = -float(float(this->config_["begin"]) - vec.center_point.x -
                ((float)J_TRACK.config_["group"][choice]["0"] + (float)J_TRACK.config_["group"][choice][std::to_string(this->cache_.cd.number)]));
    }
//    this->vd_.yaw_error = J_TRACK.config_["death"];
    const bool valid_error = std::isfinite(this->vd_.yaw_error) &&
                             this->vd_.yaw_error >= -640.0F &&
                             this->vd_.yaw_error <= 640.0F;
    const int command = this->vd_.target_status != 0 && valid_error ? 2 : 0;
    printTerminalData(
            stateName(this->target_.state),
            &vec,
            &aim,
            this->vd_.yaw_error,
            this->cache_.cd,
            command,
            this->target_.found_frame,
            this->target_.drop_frame);

    auto ori = this->cache_.ori_mat.clone();
    cv::circle(ori, aim, 3, cv::Scalar(0, 0, 255), -1);
    cv::rectangle(ori, vec.box, cv::Scalar(255, 255, 255), 2);
    cv::putText(ori,
                "score: " + std::to_string(vec.score), cv::Point(0, 50),
                cv::FONT_HERSHEY_SIMPLEX, 1, cv::Scalar(255, 255, 255), 2);
    cv::putText(ori,
                "error: " + std::to_string(this->vd_.yaw_error), cv::Point(0,  100),
                cv::FONT_HERSHEY_SIMPLEX, 1, cv::Scalar(255, 255, 255), 2);
    cv::putText(ori,
                "number: " + std::to_string(this->cache_.cd.number), cv::Point(0, 150),
                cv::FONT_HERSHEY_SIMPLEX, 1, cv::Scalar(255, 255, 255), 2);
    cv::putText(ori,
                "mode: " + std::to_string(this->cache_.cd.mode), cv::Point(0, 200),
                cv::FONT_HERSHEY_SIMPLEX, 1, cv::Scalar(255, 255, 255), 2);
    cv::putText(ori,
                "status: " + std::to_string(this->cache_.cd.status), cv::Point(0, 250),
                cv::FONT_HERSHEY_SIMPLEX, 1, cv::Scalar(255, 255, 255), 2);
    cv::putText(ori,
                "dune: " + std::to_string(this->cache_.cd.dune), cv::Point(0, 300),
                cv::FONT_HERSHEY_SIMPLEX, 1, cv::Scalar(255, 255, 255), 2);
    if (this->direct_start_mode_ && this->origin_initialized_) {
        cv::putText(ori,
                    "origin_x: " + std::to_string(this->origin_x_), cv::Point(0, 350),
                    cv::FONT_HERSHEY_SIMPLEX, 1, cv::Scalar(255, 255, 255), 2);
    }
    cv::imshow("track", ori);
    cv::waitKey(1);

    if (command == 2) {
        const float min_change = (float)J_TRACK.config_["selection"]["min_send_change_px"];
        const bool is_new_error = !this->auto_command_active_ ||
                std::fabs(this->vd_.yaw_error - this->auto_sent_yaw_error_) >= min_change;
        if (is_new_error) {
            this->sp_.send(this->vd_);
            this->auto_command_active_ = true;
            this->auto_sent_yaw_error_ = this->vd_.yaw_error;
        }
    } else if (this->auto_command_active_) {
        this->sp_.send(this->vd_);
        this->auto_command_active_ = false;
    }
}
