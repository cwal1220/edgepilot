#include "maixcam2/maix_jpeg.h"

#include "ax_sys_api.h"
#include "ax_venc_api.h"

#include <stdexcept>

JpegEncoder::JpegEncoder(int width, int height, int quality, size_t max_bytes)
    : width_(width), height_(height), quality_(quality) {
    if (AX_SYS_Init() != 0) throw std::runtime_error("AX_SYS_Init failed");
    AX_VENC_MOD_ATTR_T mod = {};
    mod.enVencType = AX_VENC_JPEG_ENCODER;
    mod.stModThdAttr.u32TotalThreadNum = 1;
    if (AX_VENC_Init(&mod) != 0) throw std::runtime_error("AX_VENC_Init (JPEG) failed");
    if (cmm_alloc(&out_, max_bytes, "edgepilot_jpeg")) read_ = cmm_map(out_.phys, out_.size);
    if (!read_) {
        cmm_free(&out_);
        AX_VENC_Deinit();
        throw std::runtime_error("JPEG output buffer allocation failed");
    }
}

JpegEncoder::~JpegEncoder() {
    cmm_unmap(read_, out_.size);
    cmm_free(&out_);
    AX_VENC_Deinit();
}

bool JpegEncoder::encode(unsigned long long src_phys) {
    size_ = 0;
    AX_JPEG_ENCODE_ONCE_PARAMS_T params = {};
    params.stJpegParam.u32Qfactor = static_cast<AX_U32>(quality_);
    params.u32Width = static_cast<AX_U32>(width_);
    params.u32Height = static_cast<AX_U32>(height_);
    params.enImgFormat = AX_FORMAT_YUV420_SEMIPLANAR;
    params.u32PicStride[0] = params.u32PicStride[1] = static_cast<AX_U32>(width_);
    params.u64PhyAddr[0] = src_phys;
    params.u64PhyAddr[1] = src_phys + static_cast<AX_U64>(width_) * height_;
    params.ulPhyAddr = out_.phys;
    params.pu8Addr = out_.virt;
    params.u32OutBufSize = static_cast<AX_U32>(out_.size);
    if (AX_VENC_JpegEncodeOneFrame(&params) != 0 || params.u32Len == 0 || params.u32Len > out_.size) return false;
    cmm_invalidate(out_.phys, read_, params.u32Len);
    size_ = params.u32Len;
    return true;
}
