#pragma once

// 웹 콘솔의 차선 변경 명령. 웹 콘솔(lane_change.py)이 파일 하나에 "left"나 "right"를 써 두면 controlsd가 0.1초마다
// 읽고 지운다. 파일은 /dev/shm(메모리)에 있어 SD가 바빠도 틱이 늦지 않는다. controlsd는 뜰 때도 한 번 읽어
// 버린다: 꺼져 있는 동안 남은 명령으로 차선을 바꾸지 않는다.

#include "common/utils_process.h"

#include <fcntl.h>
#include <unistd.h>
#include <string>

inline std::string lane_change_request_path() {
    return env_string("EDGEPILOT_LANE_CHANGE_REQUEST_PATH", "/dev/shm/edgepilot_lane_change_request");
}

// 명령 파일을 읽고 지운다. -1 왼쪽, 1 오른쪽, 파일이 없거나 다른 내용이면 0.
inline int take_lane_change_request(const std::string &path) {
    const int fd = open(path.c_str(), O_RDONLY | O_CLOEXEC);
    if (fd < 0) return 0;
    char side = 0;
    const ssize_t got = read(fd, &side, 1);
    close(fd);
    unlink(path.c_str());
    return got != 1 ? 0 : side == 'l' ? -1 : side == 'r' ? 1 : 0;
}
