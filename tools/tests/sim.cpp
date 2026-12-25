// Host only. Exercise the production recorder with simulated peripheral inputs.
#include "fake.hpp"
#include "logger.hpp"
#include <cstdio>
#include <cmath>
#include <string>
volatile bool whole_arm = true;
volatile uint8_t arm_index = 0;
unsigned calls=0;
extern "C" void __wrap_HAL_CAN_IRQHandler(CAN_HandleTypeDef*);
extern "C" void __real_HAL_CAN_IRQHandler(CAN_HandleTypeDef* can)
{
    ++calls;
    if (can->ESR & 4) can->ErrorCode=0x287;
    if (can->ESR==0x30) can->ErrorCode=0x23;
    if (irq==36 && can->RF0R) {
        if (can->ESR & 4) {
            ++bsp::can::rx_trace.skipped;
            bsp::can::rx_trace.reason=3;
        } else {
            ++bsp::can::rx_trace.popped;
            can->RF0R=0;
        }
    }
    can->ESR &= ~0x70U;
    timer.CYCCNT+=120;
}
int main(int argc,char**argv)
{
    using namespace logger;
    assert(argc==3);
    remotes::reading remote{};
    initialize(168000000);
    mark(created);
    const std::string test(argv[1]);
    uint8_t raw[9]={255,121,90,255,255,127,128,127,128};
    float axes[4]{};
    float speeds[4]={1,-1,1,-1};
    float refs[4]{};
    uint8_t reply[8]{};
    chassis::target target{};
    target.vx=0.12f;
    uint8_t bytes[8]={0,1,0xff,0xfe,0,3,0xff,0xfc};
    for (uint32_t n=0;n<6000;++n) {
        tick=n-150u;
        timer.CYCCNT=n*168000u+0xF0000000u;
        const float wave=std::sin(n*0.003f);
        target.vx=0.22f*wave;
        axes[1]=wave;
        target.vy = 0.1f * std::cos(n * 0.005f);
        target.omega = 0.4f * std::sin(n * 0.004f);
        const float rotation = target.omega * (tuning::half_length + tuning::half_width);
        const float linear[]{target.vx - target.vy - rotation, target.vx + target.vy + rotation,
            target.vx + target.vy - rotation, target.vx - target.vy + rotation};
        for (unsigned i = 0; i < 4; ++i)
        {
            refs[i] = linear[i] * tuning::direction[i] / tuning::wheel_radius;
            speeds[i] += (refs[i] - speeds[i]) * (i == 2 ? 0.009f : 0.025f);
        }
        ++state.loops;
        if(n%20==0) {
            ++state.polls;
            pad(tick,raw,axes,0,23,tick,0,0,20);
        }
        input(tick,state.last_publish,0,0,true,true,false,true,remote,0);
        for (int i=0;i<4;i++) {
            if(i==2 && n>=5900 && n<5960) continue;
            const float error = refs[i] - speeds[i];
            const auto rpm = static_cast<uint16_t>(std::lround(speeds[i] * 2160 / 6.2831853f));
            const auto current = static_cast<uint16_t>(std::lround(error * 900));
            reply[2] = rpm >> 8;
            reply[3] = rpm & 255;
            reply[4] = current >> 8;
            reply[5] = current & 255;
            feedback(i,tick,reply);
            if (test == "reconnect")
            {
                const auto command = static_cast<uint16_t>(std::lround(error * 1000));
                bytes[2*i] = command >> 8;
                bytes[2*i+1] = command & 255;
            }
        }
        hcan1.RF0R=1;
        __wrap_HAL_CAN_IRQHandler(&hcan1);
        if (test != "reconnect")
        {
            bytes[1]=static_cast<uint8_t>(80+wave*65);
        }
        sent(bytes,n==5950 ? pnxtypes::status::busy : pnxtypes::status::ok);
        sample(chassis::mode::wheel,0,target,refs,15);
        ++state.completed;
    }
    assert(state.motors[2].losses==1 && state.motors[2].online);
    assert(state.drive_head==300%drive_capacity && state.input_head==300%pad_capacity);
    assert(state.tx_busy==1 && state.popped==6000);
#ifdef CAR_LOG_VISION
    float v[3]={1.2f,0,0},lim[3]={0.7f,0,0};
    camera_frame(17,tick-4,reinterpret_cast<uint8_t*>(v),lim,speeds,34);
#endif
    if (test == "motion")
    {
        // 纯前进、纯横移、纯旋转、单轮速度和开环电流。
        const int signs[][4]{{1,-1,1,-1}, {-1,-1,1,1}, {-1,-1,-1,-1}};
        for (unsigned j = 0; j < 5; ++j)
        {
            tick += 20;
            for (unsigned i = 0; i < 4; ++i)
            {
                const auto rpm = static_cast<uint16_t>(2160 * signs[j % 3][i]);
                reply[2] = rpm >> 8;
                reply[3] = rpm & 255;
                reply[4] = 0xFB;
                reply[5] = 0x2E; // -1234
                feedback(i,tick,reply);
                refs[i] = 7.0f;
            }
            input(tick,tick,0,0,true,true,false,true,remote,0);
            auto mode = chassis::mode::wheel;
            if (j == 3)
            {
                mode = chassis::mode::velocity;
            }
            if (j == 4)
            {
                mode = chassis::mode::current;
            }
            sample(mode,1,target,refs,j == 4 ? 7 : 15);
        }
    }
    if(test=="irq" || test=="ack") {
        hcan1.ESR=0x30; irq=38;
        __wrap_HAL_CAN_IRQHandler(&hcan1);
        assert(!state.frozen && state.faults[0].esr==0x30);
        assert(state.faults[0].hal_after==0x23);
    }
    if(test=="irq") {
        hcan1.ESR=0x57; hcan1.RF0R=11;
        __wrap_HAL_CAN_IRQHandler(&hcan1);
        assert(state.trigger==bus_off && state.frozen);
        irq=36;
        for(int i=0;i<512;++i) __wrap_HAL_CAN_IRQHandler(&hcan1);
        assert(state.stalled==512 && state.popped==6000 && state.skipped==512);
        assert(state.faults[1].esr==0x57 && state.faults[5].reason==3);
        assert(state.faults[1].at.ms==state.faults[5].at.ms);
        assert(state.faults[1].at.cycles!=state.faults[5].at.cycles);
        assert(calls==6514);
    }
    if(test=="partial") {
        ++state.rx_in;
        capture.input[state.input_head-1].at.seq=0;
    }
    if(test=="lost") {
        input(tick,state.last_publish,0,0,true,false,true,false,remote,0);
        assert(state.trigger==remote_loss && !state.frozen);
        tick+=501;
        input(tick,state.last_publish,0,0,true,false,true,false,remote,0);
        assert(state.frozen);
    }
    if(test=="freeze") {
        freeze_request=1;
        input(tick,state.last_publish,0,0,true,true,false,true,remote,0);
        assert(state.trigger==manual && state.frozen);
    }
    if (test == "reconnect" || test == "overwrite" || test == "irq_link")
    {
        if (test == "irq_link")
        {
            hcan1.ESR = 4;
            irq = 38;
            __wrap_HAL_CAN_IRQHandler(&hcan1);
            assert(state.frozen && state.trigger == bus_off);
        }
        // 注入线程实际会传给记录器的状态。模拟五分钟无有效帧、两次带偏移恢复、最后回中。
        const auto start_ms = tick;
        const auto history = state.input_head;
        float stick[4]{};
        auto poll = [&](uint32_t offset, uint8_t flags, uint16_t buttons = 0)
        {
            tick = start_ms + offset;
            timer.CYCCNT = tick * 168000u;
            ++state.polls;
            pad(tick,raw,stick,buttons,flags,tick,0,0,tick-state.last_good);
        };
        auto decision = [&](bool fresh, bool waiting, uint32_t changed = 0)
        {
            ++state.loops;
            input(tick,state.last_publish,remote.buttons,0,true,fresh,waiting,fresh && !waiting,
                remote,changed);
            ++state.completed;
        };
        for (uint32_t n = 120; n <= 300000; n += 20)
        {
            poll(n,25);
            decision(false,true);
        }
        assert(state.frozen);
        const auto frozen_head = state.input_head;
        stick[3] = 0.12f;
        poll(300020,27);
        poll(300160,25);
        stick[3] = 0;
        poll(300300,27,8);
        poll(300440,25);
        poll(300580,23);
        const auto changed = tick - 40;
        decision(true,true,changed);
        remote.right_x = 0.25f;
        stick[1] = 0.25f;
        poll(300680,23);
        decision(true,true,changed);
        remote.right_x = 0;
        stick[1] = 0;
        poll(300700,23);
        decision(true,false,changed);
        assert(state.input_head == frozen_head);
        if (test == "irq_link")
        {
            assert(state.input_head == history && state.faults[1].esr == 4);
        }
        if (test == "overwrite")
        {
            for (unsigned i = 1; i <= 80; ++i)
            {
                poll(300700+i*20,i%2 ? 11 : 23);
                decision(i%2 == 0,i%2 != 0);
            }
            capture.pad_link[3].at.seq = 0; // 读取时最后一个槽尚未提交
        }
    }
    if (test == "permission")
    {
        tick += 20;
        pad(tick,raw,axes,0,11,tick,0,0,39);
        tick += 20;
        pad(tick,raw,axes,0,23,tick,0,0,20);
        tick += 500;
        pad(tick,raw,axes,0,23,tick,0,0,500);
    }
    if (test == "short")
    {
        const auto last = state.last_good;
        tick = last + 100;
        pad(tick,raw,axes,0,17,tick,0,0,100);
        assert(capture.pad_link[1].at.seq == 0);
        tick = last + 101;
        input(tick,last,0,0,true,false,true,false,remote,0);
        tick = last + 120;
        pad(tick,raw,axes,0,25,tick,0,0,120);
        tick = last + 400;
        float centered[4]{};
        pad(tick,raw,centered,0,23,tick,0,0,400);
        const auto switched = tick - 120;
        input(tick,tick,0,0,true,true,true,false,remote,switched);
        ++tick;
        input(tick,state.last_publish,0,0,true,true,false,true,remote,switched);
        for (uint32_t n = 420; n <= 600; n += 20)
        {
            tick = last + n;
            pad(tick,raw,centered,0,23,tick,0,0,20);
        }
        tick = last + 601;
        input(tick,state.last_publish,0,0,true,true,false,true,remote,switched);
    }
    auto* out=std::fopen(argv[2],"wb");
    assert(out && std::fwrite(&capture,sizeof(capture),1,out)==1);
    std::fclose(out);
    std::printf("PASS %s %zu bytes\n", argv[1],sizeof(capture));
}
