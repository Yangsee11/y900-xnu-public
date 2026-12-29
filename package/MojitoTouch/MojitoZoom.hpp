// SPDX-License-Identifier: BSD-2-Clause-Patent
// A two-finger spread only reaches this helper after the existing touch
// tracker selected pinch over scroll. No held modifiers across reports.
#pragma once
#include "MojitoSetupGesture.hpp"
namespace mojito_setup {
struct Zoom {
    int32_t consumed=0;
    uint64_t previous=0;
    unsigned issued=0;
    bool active=false,suppressed=false;
    Key sample(bool pinching,int32_t units,uint64_t now) {
        if(!pinching){*this=Zoom{};return Key::None;}
        if(!active){active=true;consumed=units;return Key::None;}
        const int64_t motion=int64_t(units)-consumed;
        if(motion>60 || motion < -60 || (issued && now<previous))suppressed=true;
        if(suppressed || issued>=6 || (issued && now-previous<140))return Key::None;
        if(motion<9 && motion > -9)return Key::None;
        consumed=units;previous=now;++issued;
        return motion>0?Key::Bigger:Key::Smaller;
    }
};
} // namespace mojito_setup
