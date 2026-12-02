#include "image_preprocess.h"
#include <iostream>
#include <numeric>
#include <stdexcept>
static void check(bool b,const char* message){if(!b)throw std::runtime_error(message);}
int main(){try{
    cv::Mat image(240,320,CV_8UC3,cv::Scalar(210,210,210));
    cv::rectangle(image,cv::Rect(0,0,320,35),cv::Scalar(0,0,0),cv::FILLED);
    cv::rectangle(image,cv::Rect(140,72,40,168),cv::Scalar(30,30,30),cv::FILLED);
    ImageSettings s; auto p=preprocess_image(image,s,true);
    check(p.original.size()==image.size(),"No debe estirar la imagen");
    check(p.roi==cv::Rect(0,72,320,168),"ROI 30-100");
    check(p.pixels==53760,"Cantidad de pixeles ROI");
    check(p.histogram[0]==0,"El negro EXCLUIDO no entra al histograma");
    check(p.histogram[30]==6720 && p.histogram[210]==47040,"Histograma antes");
    check(std::accumulate(p.histogram.begin(),p.histogram.end(),0)==p.pixels,"Suma del histograma");
    check(cv::countNonZero(p.cleaned.rowRange(0,72))==0,"Borde superior excluido");
    check(cv::countNonZero(p.thresholded)==6720,"Umbral manual");
    check(cv::countNonZero(p.cleaned!=p.thresholded)==0,"Limpieza apagada");
    check(std::abs(p.foreground_percent-12.5)<0.001,"Porcentaje solo ROI");
    const auto histogram_mean=[](const std::array<int,256>& histogram) {
        long long sum=0,count=0;
        for(int i=0;i<256;++i) {sum+=static_cast<long long>(i)*histogram[i];count+=histogram[i];}
        return count ? static_cast<double>(sum)/count:0.0;
    };
    ImageSettings gamma_settings; gamma_settings.gamma_x100=200;
    auto gamma_dark=preprocess_image(image,gamma_settings,true);
    check(histogram_mean(gamma_dark.adjusted_histogram)<histogram_mean(gamma_dark.histogram),
          "Gamma mayor que uno oscurece tonos medios");
    gamma_settings.gamma_x100=50;
    auto gamma_light=preprocess_image(image,gamma_settings,true);
    check(histogram_mean(gamma_light.adjusted_histogram)>histogram_mean(gamma_light.histogram),
          "Gamma menor que uno aclara tonos medios");
    s.threshold=29;auto q=preprocess_image(image,s,true);
    check(cv::countNonZero(q.cleaned)==0,"Umbral 29 excluye valor 30");
    s.threshold=30;q=preprocess_image(image,s,true);
    check(cv::countNonZero(q.cleaned)==6720,"Umbral incluye igualdad");
    s.threshold_mode=1;q=preprocess_image(image,s,true);
    check(q.applied_threshold==q.otsu_threshold,"Otsu automatico");
    check(cv::countNonZero(q.cleaned)==6720,"Otsu para imagen bimodal");
    s.equalization=1;q=preprocess_image(image,s,true);
    check(q.adjusted_histogram[0]==6720 && q.adjusted_histogram[255]==47040,"Ecualizacion global");
    s.equalization=2;s.contrast=15;s.blur=2;s.closing=2;s.opening=2;
    q=preprocess_image(image,s,true);
    check(std::accumulate(q.adjusted_histogram.begin(),q.adjusted_histogram.end(),0)==q.pixels,"Histograma tras CLAHE");
    check(cv::countNonZero(q.cleaned.rowRange(0,72))==0,"Morfologia no escapa ROI");
    s.roi_top=55;s.roi_bottom=80;q=preprocess_image(image,s,true);
    check(q.roi.y==132 && q.roi.height==60,"ROI superior e inferior");
    check(cv::countNonZero(q.cleaned.rowRange(192,240))==0,"Fondo inferior excluido");
    for(auto size:{cv::Size(1,1),cv::Size(161,121),cv::Size(640,480)}){
        cv::Mat flat(size,CV_8UC3,cv::Scalar(80,80,80));s=ImageSettings{};
        q=preprocess_image(flat,s,true);
        check(q.cleaned.size()==size && q.pixels>0,"Dimensiones nativas y ROI valida");
    }
    auto noStudy=preprocess_image(image,ImageSettings{},false);
    check(cv::countNonZero(noStudy.cleaned!=p.cleaned)==0,"Misma mascara con estudio apagado");
    check(noStudy.gray.empty(),"Sin vistas extra cuando nadie estudia");
    std::cout<<"OK: ROI nativa, histogramas solo ROI, umbral, Otsu, ecualizacion, limpieza y dimensiones\n";
    return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<"\n";return 1;}}
