#include "file_playback.h"
#include <cmath>
#include <algorithm>

bool FilePlayback::open(const std::string& path) {
    std::lock_guard<std::mutex> lock(mutex_);
    path_=path;
    if (!local_video_path(path) || !cap_.open(path, cv::CAP_FFMPEG)) {
        info_.status="ERROR: NO SE PUDO ABRIR EL VIDEO"; info_.ended=true; return false;
    }
    const double fps=cap_.get(cv::CAP_PROP_FPS);
    info_.fps_estimated=!std::isfinite(fps) || fps<1 || fps>240;
    info_.source_fps=info_.fps_estimated ? 25 : fps;
    const double count=cap_.get(cv::CAP_PROP_FRAME_COUNT);
    info_.duration_ms=std::isfinite(count) && count>0 ? count*1000/info_.source_fps : 0;
    info_.width=static_cast<int>(cap_.get(cv::CAP_PROP_FRAME_WIDTH));
    info_.height=static_cast<int>(cap_.get(cv::CAP_PROP_FRAME_HEIGHT));
    info_.status="PAUSA";
    return true;
}
void FilePlayback::command(const std::string& action) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (action=="restart") { restart_=true; info_.paused=false; }
    else if (action=="play") {
        if (info_.ended) restart_=true;
        info_.paused=false; reanchor_=true;
    } else if (action=="pause") { info_.paused=true; reanchor_=true; }
    else if (action=="step" && !info_.ended) {
        info_.paused=true; step_=true; reanchor_=true;
    } else if (action=="loop_on") info_.loop=true;
    else if (action=="loop_off") info_.loop=false;
}
SharedState::PlaybackStatus FilePlayback::status() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return info_;
}
FilePlayback::Result FilePlayback::poll(cv::Mat& frame, uint64_t revision, double now_ms) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (restart_) {
        restart_=false; step_=false;
        if (!cap_.isOpened() || !cap_.set(cv::CAP_PROP_POS_FRAMES,0)) {
            cap_.release();
            if (!cap_.open(path_,cv::CAP_FFMPEG)) {
                info_.status="ERROR: NO SE PUDO REINICIAR"; info_.ended=true;
                return Result::Waiting;
            }
        }
        cached_.release(); pending_.release();
        decoded_=0; previous_pts_=-1; reanchor_=true;
        info_.frame_index=0; info_.position_ms=0; info_.ended=false; ++info_.epoch;
    }
    if (!cap_.isOpened()) return Result::Waiting;
    if (!cached_.empty() && (info_.ended || (info_.paused && !step_))) {
        if (!info_.ended) info_.status="PAUSA";
        if (revision!=revision_) {
            revision_=revision; frame=cached_; return Result::Reprocess;
        }
        return Result::Waiting;
    }
    if (pending_.empty()) {
        if (!cap_.read(pending_) || pending_.empty()) {
            const double count=cap_.get(cv::CAP_PROP_FRAME_COUNT);
            const bool premature=std::isfinite(count) && count>0 && decoded_+1<count;
            info_.ended=true; info_.paused=true;
            info_.status=premature ? "ERROR DE LECTURA" : "FIN DEL VIDEO";
            if (info_.loop && !premature) { restart_=true; info_.paused=false; }
            return Result::Waiting;
        }
        double pts=cap_.get(cv::CAP_PROP_POS_MSEC);
        const double period=1000/info_.source_fps;
        if (!std::isfinite(pts) || pts<0 || (decoded_>0 && pts<=previous_pts_))
            pts=decoded_==0 ? 0 : previous_pts_+period;
        if (decoded_==0) pts=0;
        pending_pts_=pts; previous_pts_=pts; ++decoded_;
    }
    if (reanchor_) {
        anchor_=now_ms-info_.position_ms; reanchor_=false;
    }
    if (!cached_.empty() && !step_ && now_ms<anchor_+pending_pts_)
        return Result::Waiting;
    // No descartar cuadros ni reproducir una rafaga para compensar un PC lento.
    if (now_ms>anchor_+pending_pts_+100) anchor_=now_ms-pending_pts_;
    cached_=pending_; pending_.release(); frame=cached_;
    info_.position_ms=pending_pts_; info_.frame_index=decoded_;
    info_.status=info_.paused ? "PAUSA" : "REPRODUCIENDO";
    step_=false; revision_=revision;
    return Result::Frame;
}
