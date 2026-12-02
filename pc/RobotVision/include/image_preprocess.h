#pragma once
#include <opencv2/opencv.hpp>
#include <array>

// Misma segmentacion en camara y archivo. Coordenadas nativas, sin centimetros.
struct ImageSettings {
    int roi_top=30, roi_bottom=100;
    int threshold=75, threshold_mode=0; // 0 manual, 1 Otsu
    int gamma_x100=100; // 100=neutro; >100 oscurece; <100 aclara
    int equalization=0, contrast=0; // 0 ninguna, 1 global, 2 CLAHE
    int blur=0, closing=0, opening=0; // radios; kernel = 2*r+1
};
struct ImageStages {
    cv::Mat original, gray, adjusted, thresholded, cleaned;
    cv::Rect roi;
    ImageSettings settings;
    std::array<int,256> histogram{}, adjusted_histogram{};
    double applied_threshold=0, otsu_threshold=0, foreground_percent=0, mean=0;
    int pixels=0;
};
ImageStages preprocess_image(const cv::Mat& bgr, ImageSettings settings, bool study);
