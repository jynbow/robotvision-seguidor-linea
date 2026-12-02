#include "file_playback.h"
#include "udp_controller.h"
#include <filesystem>
#include <fstream>
#include <chrono>
#include <iostream>
#include <stdexcept>

static void check(bool ok, const char* msg) { if(!ok) throw std::runtime_error(msg); }
int main() {
    try {
        check(!local_video_path("http://192.168.4.50:81/stream"), "URL prohibida");
        check(!local_video_path("\\\\server\\share\\video.avi"), "UNC prohibido");
        check(!local_video_path("rtsp:stream"), "protocolo prohibido");
        check(local_video_path("C:\\video con espacios.avi"), "ruta con espacios");
        char name[]="test"; char* args[]={name};
        check(!parse_run_options(1,args).offline,"default live");
        char flag[]="--port", invalid[]="0"; char* bad[]={name,flag,invalid};
        bool rejected=false;
        try { parse_run_options(3,bad); } catch(...) { rejected=true; }
        check(rejected,"puerto invalido");

        // Salida defensiva: NINGUNO de estos envios crea o usa un socket real.
        SharedState offline(true);
        UdpController preview(true);
        check(preview.init(),"init preview");
        check(preview.send_command("forward",offline),"preview manual");
        check(preview.send_speed_references(100,70,offline),"preview referencias");
        check(!offline.motor_connected && offline.speed_ref_m1_rpm==100,"sin hardware");
        UdpController uninitialized_live;
        check(uninitialized_live.send_speed_references(50,50,offline),"segunda barrera por estado");

        auto path=std::filesystem::temp_directory_path()/
            ("robotvision-video-test-"+std::to_string(
                std::chrono::steady_clock::now().time_since_epoch().count())+".avi");
        const std::string file=path.u8string();
        {
            cv::VideoWriter writer(file,cv::VideoWriter::fourcc('M','J','P','G'),10,{320,240});
            check(writer.isOpened(),"crear video sintetico");
            for(int i=0;i<4;++i) {
                cv::Mat image(240,320,CV_8UC3,cv::Scalar(210,210,210));
                cv::rectangle(image,{120+i*10,0},{145+i*10,239},{0,0,0},cv::FILLED);
                writer.write(image);
            }
        }
        {
            FilePlayback player;
            check(player.open(file),"abrir archivo");
            cv::Mat frame;
            using R=FilePlayback::Result;
            check(player.poll(frame,0,1000)==R::Frame,"primer cuadro pausado");
            check(player.status().frame_index==1 && player.status().paused,"pausa inicial");
            cv::Mat first=frame.clone();
            check(player.poll(frame,0,1500)==R::Waiting,"pausa sin avance");
            check(player.poll(frame,1,1500)==R::Reprocess,"slider en pausa");
            check(cv::norm(first,frame)==0,"reprocesa mismo cuadro");
            player.command("play");
            check(player.poll(frame,1,2000)==R::Waiting,"reanclar tras pausa");
            check(player.poll(frame,1,2090)==R::Waiting,"no adelantar 10 FPS");
            check(player.poll(frame,1,2101)==R::Frame,"siguiente a 100ms");
            check(cv::norm(first,frame)>0,"cuadro distinto");
            player.command("pause");
            check(player.poll(frame,1,2200)==R::Waiting,"pausa");
            player.command("step");
            check(player.poll(frame,1,2200)==R::Frame,"paso a paso");
            check(player.status().paused && player.status().frame_index==3,"un solo paso");
            check(player.poll(frame,1,9000)==R::Waiting,"sin avance tras paso");
            player.command("step"); check(player.poll(frame,1,9000)==R::Frame,"ultimo");
            player.command("step"); check(player.poll(frame,1,9001)==R::Waiting,"EOF");
            check(player.status().ended,"fin explicito sin reconexion");
            player.command("restart");
            check(player.poll(frame,1,10000)==R::Frame,"reinicio");
            check(player.status().epoch==1 && cv::norm(first,frame)==0,"reinicio limpio");
            player.command("loop_on");
            player.poll(frame,1,10101); player.poll(frame,1,10201); player.poll(frame,1,10301);
            player.poll(frame,1,10401);
            check(player.poll(frame,1,10402)==R::Frame,"repeticion");
            check(player.status().epoch==2,"epoch repeticion");
        }
        std::filesystem::remove(path); // Solo el video temporal creado por esta prueba.
        std::cout<<"OK: archivo, ritmo, pausa, paso, ajustes, EOF, repeticion y salida sin motores\n";
        return 0;
    } catch(const std::exception& e) {
        std::cerr<<"FAIL: "<<e.what()<<"\n"; return 1;
    }
}
