#pragma once

// AX620E 하드웨어 JPEG 인코더. NV12 CMM 프레임 하나를 그 자리에서 바로 인코딩한다: 복사하지 않으므로 IVPS 큐를 쓰지
// 않는다(보드의 TDP·VPP 큐 네 쌍은 camerad·modeld·overlayd·recordd가 다 쓴다, docs/runtime.md). MSP SDK를 직접 쓰며
// AX 헤더는 이 파일 밖으로 새지 않는다. AX_SYS_Init은 생성자가 한다.

#include "maixcam2/maix_cmm.h"

#include <cstddef>
#include <cstdint>

class JpegEncoder {
public:
    // quality는 1~99. 결과가 max_bytes를 넘으면 그 프레임은 실패한다. 하드웨어를 열지 못하면 던진다.
    JpegEncoder(int width, int height, int quality, size_t max_bytes);
    ~JpegEncoder();
    JpegEncoder(const JpegEncoder &) = delete;
    JpegEncoder &operator=(const JpegEncoder &) = delete;

    // src_phys(NV12 CMM, 행 간격은 폭)를 인코딩한다. 끝날 때까지 기다린다. 성공하면 data()에 size()바이트가 있다.
    bool encode(unsigned long long src_phys);
    const uint8_t *data() const { return read_; }
    size_t size() const { return size_; }

private:
    int width_;
    int height_;
    int quality_;
    CmmBlock out_;             // 하드웨어가 쓰는 블록
    uint8_t *read_ = nullptr;  // 같은 블록의 캐시 매핑(캐시 없는 매핑은 읽기가 서너 배 느리다, maix_cmm.h)
    size_t size_ = 0;
};
