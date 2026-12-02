#pragma once
#include <string>
#include <filesystem>
#include <stdexcept>

// La seleccion de origen solo existe al arrancar, no mediante mensajes web.
struct RunOptions {
    bool offline = false, help = false;
    std::string video;
    unsigned short port = 8081;
};
inline bool local_video_path(const std::string& value) {
    if (value.empty() || value.find("://") != std::string::npos ||
        value.rfind("\\\\",0)==0 || value.rfind("//",0)==0) return false;
    const auto colon=value.find(':');
    return colon==std::string::npos || (colon==1 &&
        ((value[0]>='A' && value[0]<='Z') || (value[0]>='a' && value[0]<='z')) &&
        value.size()>2 && (value[2]=='/' || value[2]=='\\'));
}
inline RunOptions parse_run_options(int argc, char** argv) {
    RunOptions result;
    bool port_set=false;
    for (int i=1;i<argc;++i) {
        std::string arg=argv[i];
        if (arg=="--help" || arg=="-h") result.help=true;
        else if (arg=="--video" && i+1<argc) {
            if (result.offline) throw std::runtime_error("Solo se admite un video.");
            result.offline=true; result.video=argv[++i];
        } else if (arg=="--port" && i+1<argc) {
            std::string value=argv[++i];
            if (value.empty() || value.find_first_not_of("0123456789")!=std::string::npos)
                throw std::runtime_error("Puerto no valido.");
            const auto n=std::stoul(value);
            if(n<1024 || n>65535) throw std::runtime_error("Puerto fuera de rango.");
            result.port=static_cast<unsigned short>(n); port_set=true;
        } else throw std::runtime_error("Argumento no valido: "+arg);
    }
    if (result.offline && !port_set) result.port=8082;
    if (!result.help && result.offline &&
        (!local_video_path(result.video) ||
         !std::filesystem::is_regular_file(std::filesystem::u8path(result.video))))
        throw std::runtime_error("Seleccione un archivo de video local existente, no una URL.");
    return result;
}
