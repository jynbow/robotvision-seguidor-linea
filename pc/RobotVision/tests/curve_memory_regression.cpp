// Pruebas aisladas: no red, ni camara, ni comandos a motores.
#include "curve_memory.h"
#include <cassert>
#include <iostream>

static LineResult corner(int sign=1) {
    LineResult l;
    l.detected=true; l.corner_detected=true; l.turn_angle_deg=90.0f*sign;
    l.path_length_cm=17.5f;
    l.ground_path={{0,18.5},{0,20},{0,22},{0,24},
                   {2.0*sign,24},{4.0*sign,24},{8.0*sign,24},{12.0*sign,24}};
    return l;
}
static WheelOdometry ready_pose() {
    WheelOdometry o; o.ready=true; o.generation=1; return o;
}
static void arm(CurveMemory& m, WheelOdometry& o, int sign=1) {
    for(int i=0;i<3;++i) {
        auto r=m.step(corner(sign),true,true,o,1000+i*30);
        assert(!r.stop && !r.use_memory);
    }
}
static MotorTelemetry sample(int64_t l, int64_t r, uint32_t tick, uint64_t now) {
    MotorTelemetry t; t.valid=true; t.driver_enabled=true; t.cpr=140;
    t.left_count=l; t.right_count=r; t.sample_ms=tick; t.received_ms=now;
    t.boot_id=12; return t;
}
int main() {
    // Cuentas reales y signos: una vuelta por rueda -> circunferencia.
    WheelOdometry odo;
    assert(!odo.update(sample(0,0,100,1000),1000));
    assert(odo.update(sample(140,140,600,1500),1500));
    assert(std::abs(odo.pose.y-2*MEMORY_PI)<1e-4);
    assert(std::abs(odo.pose.x)<1e-5 && std::abs(odo.pose.yaw)<1e-5);
    assert(odo.update(sample(280,140,1100,2000),2000));
    assert(odo.pose.yaw>0 && odo.pose.x>0);
    auto reboot=sample(0,0,10,2100); reboot.boot_id=13;
    auto generation=odo.generation;
    assert(!odo.update(reboot,2100) && odo.generation>generation);
    auto next=reboot; next.sample_ms=30; next.received_ms=2120;
    assert(odo.update(next,2120));
    assert(!odo.update(next,2500)); // muestra vieja
    WheelOdometry jump; jump.update(sample(0,0,100,1000),1000);
    assert(!jump.update(sample(100000,0,120,1020),1020));
    WheelOdometry wrapped;
    wrapped.update(sample(INT32_MAX-2,INT32_MAX-2,UINT32_MAX-10,1000),1000);
    assert(wrapped.update(sample(INT32_MIN+2,INT32_MIN+2,10,1021),1021));

    LineResult lost;
    auto o=ready_pose();
    CurveMemory m;
    assert(!m.step(lost,true,true,o,900).use_memory); // no curva
    m.step(corner(),true,true,o,1000); // un solo cuadro no autoriza
    assert(!m.step(lost,true,true,o,1030).use_memory);
    m.reset();
    m.step(corner(),true,true,o,1000);
    m.step(corner(),false,true,o,1010);
    m.step(corner(),false,true,o,1020); // duplicados no confirman
    assert(!m.step(lost,true,true,o,1030).use_memory);
    m.reset(); arm(m,o);
    auto r=m.step(lost,true,true,o,1090);
    assert(r.use_memory && !r.stop);
    o.pose.y=20; o.pose.wheel_travel=20;
    r=m.step(lost,true,true,o,1800);
    assert(r.use_memory && r.curvature>0); // derecha, reaccion al avance real
    assert(std::abs(r.curvature)<=2.0/WHEEL_TRACK_CM+1e-6);
    m.reset(); o=ready_pose(); arm(m,o,-1);
    m.step(lost,true,true,o,1090); o.pose.y=20; o.pose.wheel_travel=20;
    r=m.step(lost,true,true,o,1800);
    assert(r.use_memory && r.curvature<0); // simetria izquierda
    m.reset(); o=ready_pose(); arm(m,o); m.step(lost,true,true,o,1090);
    assert(m.step(lost,true,false,o,1100).stop); // sin video: no memoria
    m.reset(); arm(m,o); m.step(lost,true,true,o,1090);
    auto covered=lost; covered.scene_obscured=true;
    assert(m.step(covered,true,true,o,1100).stop); // lente tapada
    m.reset(); arm(m,o); m.step(lost,true,true,o,1090); o.ready=false;
    assert(m.step(lost,true,true,o,1100).stop);
    m.reset(); o=ready_pose(); arm(m,o); m.step(lost,true,true,o,1090); ++o.generation;
    assert(m.step(lost,true,true,o,1100).stop); // reset de cuentas
    m.reset(); arm(m,o); m.step(lost,true,true,o,1090);
    assert(m.step(lost,true,true,o,1900).stop); // atascado
    m.reset(); arm(m,o); m.step(lost,true,true,o,1090);
    o.pose.wheel_travel=30.1;
    assert(m.step(lost,true,true,o,1200).stop);
    m.reset(); o=ready_pose(); arm(m,o); m.step(lost,true,true,o,1090);
    o.pose.yaw_travel=131*MEMORY_PI/180;
    assert(m.step(lost,true,true,o,1200).stop);
    m.reset(); o=ready_pose(); arm(m,o); m.step(lost,true,true,o,1090);
    assert(m.step(lost,true,true,o,6090).stop); // plazo maximo
    assert(m.step(corner(),true,true,o,6100).stop); // enclavamiento
    m.reset(); o=ready_pose(); arm(m,o); m.step(lost,true,true,o,1090);
    o.pose={4,24,MEMORY_PI/2,24,MEMORY_PI/2};
    LineResult exit; exit.detected=true;
    exit.ground_path={{0,18.5},{0,20},{0,25},{0,30}};
    auto wrong=exit; for(auto& p:wrong.ground_path) p.x+=8;
    assert(m.step(wrong,true,true,o,1500).use_memory);
    assert(m.step(exit,true,true,o,1530).use_memory);
    assert(m.step(exit,false,true,o,1540).use_memory);
    assert(m.step(exit,true,true,o,1560).use_memory);
    r=m.step(exit,true,true,o,1590);
    assert(!r.use_memory && !r.stop && !m.active());
    m.reset(); o=ready_pose(); arm(m,o);
    assert(!m.step(lost,true,true,o,5000).use_memory); // curva antigua
    // Cierre cinemático simulado: la curva queda por delante del eje pero
    // desaparece del campo de vision. No basta con repetir el ultimo giro.
    m.reset(); o=ready_pose(); arm(m,o); o.pose.y=8; o.pose.wheel_travel=8;
    bool recovered=false;
    for (int step=0; step<165; ++step) {
        const uint64_t now=1090+step*30;
        auto observed=lost;
        if (o.pose.yaw>60*MEMORY_PI/180) {
            observed.detected=true;
            observed.ground_path.clear();
            for (double x : {25.0,30.0,35.0,40.0})
                observed.ground_path.push_back(to_robot({x,24},o.pose));
        }
        auto decision=m.step(observed,true,true,o,now);
        assert(!decision.stop);
        if (!decision.use_memory) { recovered=true; break; }
        const double turn=std::clamp(decision.curvature*WHEEL_TRACK_CM/2,-1.0,1.0);
        const double base=std::min(60.0,100.0/(1.0+std::abs(turn)));
        const double speed=base*MEMORY_PI*WHEEL_DIAMETER_CM/60.0;
        const double yaw_step=decision.curvature*speed*0.03;
        o.pose.x+=speed*0.03*std::sin(o.pose.yaw+yaw_step/2);
        o.pose.y+=speed*0.03*std::cos(o.pose.yaw+yaw_step/2);
        o.pose.yaw+=yaw_step;
        o.pose.wheel_travel+=speed*0.03;
        o.pose.yaw_travel+=std::abs(yaw_step);
    }
    assert(recovered);
    std::cout<<"OK: odometria, confirmacion, curvas izquierda/derecha, recuperacion y seguridades\n";
}
