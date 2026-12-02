#pragma once
#include "config.h"
#include "run_options.h"
#include <opencv2/opencv.hpp>
#include <mutex>

// Solo cambia la adquisicion. La deteccion y el controlador son los del carro.
class FilePlayback {
public:
    enum class Result { Waiting, Frame, Reprocess };
    bool open(const std::string& path);
    void command(const std::string& action);
    Result poll(cv::Mat& frame, uint64_t revision, double now_ms);
    SharedState::PlaybackStatus status() const;
private:
    mutable std::mutex mutex_;
    cv::VideoCapture cap_;
    SharedState::PlaybackStatus info_;
    std::string path_;
    cv::Mat cached_, pending_;
    double pending_pts_=0, previous_pts_=-1, anchor_=0;
    uint64_t decoded_=0, revision_=0;
    bool restart_=false, step_=false, reanchor_=true;
};
