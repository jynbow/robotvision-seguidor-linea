#include "image_preprocess.h"
#include <algorithm>
#include <cmath>
#include <stdexcept>

ImageStages preprocess_image(const cv::Mat& bgr, ImageSettings s, bool study) {
    if(bgr.empty() || bgr.type()!=CV_8UC3)
        throw std::invalid_argument("Se requiere una imagen BGR de 8 bits");
    s.roi_top=std::clamp(s.roi_top,0,90);
    s.roi_bottom=std::clamp(s.roi_bottom,s.roi_top+10,100);
    s.threshold=std::clamp(s.threshold,0,255);
    s.threshold_mode=std::clamp(s.threshold_mode,0,1);
    s.gamma_x100=std::clamp(s.gamma_x100,20,300);
    s.equalization=std::clamp(s.equalization,0,2);
    s.contrast=std::clamp(s.contrast,0,30);
    s.blur=std::clamp(s.blur,0,5);
    s.closing=std::clamp(s.closing,0,12);
    s.opening=std::clamp(s.opening,0,6);
    ImageStages out; out.original=bgr; out.settings=s;
    const int top=std::min(bgr.rows-1,bgr.rows*s.roi_top/100);
    const int bottom=std::clamp(bgr.rows*s.roi_bottom/100,top+1,bgr.rows);
    out.roi=cv::Rect(0,top,bgr.cols,bottom-top);
    out.pixels=out.roi.area();
    cv::Mat gray, adjusted, binary;
    cv::cvtColor(bgr(out.roi),adjusted,cv::COLOR_BGR2GRAY);
    // El gris original solo se conserva cuando la vista de estudio lo usa.
    if(study) gray=adjusted.clone();
    if(s.gamma_x100!=100) {
        thread_local int cached_gamma_x100=-1;
        thread_local cv::Mat gamma_lut;
        if(cached_gamma_x100!=s.gamma_x100) {
            const double gamma=static_cast<double>(s.gamma_x100)/100.0;
            gamma_lut.create(1,256,CV_8UC1);
            for(int i=0;i<256;++i)
                gamma_lut.at<uchar>(i)=cv::saturate_cast<uchar>(
                    255.0*std::pow(static_cast<double>(i)/255.0,gamma));
            cached_gamma_x100=s.gamma_x100;
        }
        cv::LUT(adjusted,gamma_lut,adjusted);
    }
    if(s.blur>0)
        cv::GaussianBlur(adjusted,adjusted,cv::Size(2*s.blur+1,2*s.blur+1),0);
    if(s.equalization==1) cv::equalizeHist(adjusted,adjusted);
    else if(s.equalization==2) {
        thread_local int cached_clahe_contrast=-1;
        thread_local cv::Ptr<cv::CLAHE> clahe;
        if(!clahe || cached_clahe_contrast!=s.contrast) {
            clahe=cv::createCLAHE(1.0+s.contrast*0.10,cv::Size(8,8));
            cached_clahe_contrast=s.contrast;
        }
        clahe->apply(adjusted,adjusted);
    }
    if(study || s.threshold_mode==1) {
        cv::Mat proposal;
        out.otsu_threshold=cv::threshold(adjusted,proposal,0,255,
                                         cv::THRESH_BINARY_INV|cv::THRESH_OTSU);
        if(s.threshold_mode==1) binary=proposal;
    }
    out.applied_threshold=s.threshold_mode==1 ? out.otsu_threshold:s.threshold;
    if(binary.empty())
        cv::threshold(adjusted,binary,out.applied_threshold,255,cv::THRESH_BINARY_INV);
    // Negro fuera de la ROI: solo el rectangulo seleccionado aporta candidatos.
    out.cleaned=cv::Mat::zeros(bgr.size(),CV_8UC1);
    if(study) {
        out.gray=cv::Mat::zeros(bgr.size(),CV_8UC1);
        out.adjusted=cv::Mat::zeros(bgr.size(),CV_8UC1);
        out.thresholded=cv::Mat::zeros(bgr.size(),CV_8UC1);
        gray.copyTo(out.gray(out.roi)); adjusted.copyTo(out.adjusted(out.roi));
        binary.copyTo(out.thresholded(out.roi));
        for(int y=0;y<gray.rows;++y)
            for(int x=0;x<gray.cols;++x) {
                ++out.histogram[gray.at<uchar>(y,x)];
                ++out.adjusted_histogram[adjusted.at<uchar>(y,x)];
            }
        out.mean=cv::mean(gray)[0];
        out.foreground_percent=100.0*cv::countNonZero(binary)/out.pixels;
    }
    // Operaciones sobre la ROI, no sobre el relleno negro excluido.
    // BORDER_ISOLATED evita leer pixeles del Mat padre por accidente.
    if(s.closing>0) {
        thread_local int cached_closing=-1;
        thread_local cv::Mat closing_kernel;
        if(cached_closing!=s.closing) {
            closing_kernel=cv::getStructuringElement(
                cv::MORPH_ELLIPSE,cv::Size(2*s.closing+1,2*s.closing+1));
            cached_closing=s.closing;
        }
        cv::morphologyEx(binary,binary,cv::MORPH_CLOSE,closing_kernel,cv::Point(-1,-1),1,
                        cv::BORDER_CONSTANT|cv::BORDER_ISOLATED,cv::morphologyDefaultBorderValue());
    }
    if(s.opening>0) {
        thread_local int cached_opening=-1;
        thread_local cv::Mat opening_kernel;
        if(cached_opening!=s.opening) {
            opening_kernel=cv::getStructuringElement(
                cv::MORPH_ELLIPSE,cv::Size(2*s.opening+1,2*s.opening+1));
            cached_opening=s.opening;
        }
        cv::morphologyEx(binary,binary,cv::MORPH_OPEN,opening_kernel,cv::Point(-1,-1),1,
                        cv::BORDER_CONSTANT|cv::BORDER_ISOLATED,cv::morphologyDefaultBorderValue());
    }
    binary.copyTo(out.cleaned(out.roi));
    return out;
}
