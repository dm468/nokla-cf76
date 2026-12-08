/* msmfb.h — the parts of the Qualcomm MDSS fbdev uapi (msm_mdp_ext.h, msm_ion.h of the msm-4.9 kernel) used to push
 * frames to the Nokia 2780 SPI panel through MSMFB_ATOMIC_COMMIT (how KaiOS's hwcomposer does it), see fb.c.
 * 32-bit ARM layout (pointers are 4 bytes).  Driver path (drivers/video/fbdev/msm/mdss_spi_display.c):
 *   commit ioctl -> mdss_fb_pan_idle (previous kickoff issued) -> pre_commit: dma_buf kmap of the layer buffer,
 *   memcpy into the driver's back buffer (stride = fb0 fix.line_length), wait until the previous SPI transfer is done,
 *   swap front/back, return (release/retire fence fds created) -> display thread: kickoff = wait for the panel TE
 *   interrupt, spi_async of the whole frame (153600 bytes, 16-bit words, 50 MHz) and return.
 * So the ioctl does not wait for its own transfer: the next frame is copied while the current one is on the wire. */
#ifndef MSMFB_H
#define MSMFB_H
#include <stdint.h>
#include <sys/ioctl.h>

/* ION (legacy msm-4.9 ABI) */
struct msm_ion_alloc { uint32_t len, align, heap_id_mask, flags; int handle; };
struct msm_ion_fd { int handle, fd; };
struct msm_ion_handle { int handle; };
#define MSM_ION_IOC_ALLOC   _IOWR('I', 0, struct msm_ion_alloc)
#define MSM_ION_IOC_FREE    _IOWR('I', 1, struct msm_ion_handle)
#define MSM_ION_IOC_SHARE   _IOWR('I', 4, struct msm_ion_fd)
#define MSM_ION_SYSTEM_HEAP 25
#define MSM_ION_FLAG_CACHED 1u

struct mdp_rect32 { uint32_t x, y, w, h; };
struct mdp_layer_plane32 { int fd; uint32_t offset, stride; };
struct mdp_layer_buffer32 {
    uint32_t width, height, format;
    struct mdp_layer_plane32 planes[4];
    uint32_t plane_count;
    uint32_t comp_numer, comp_denom;
    int fence;
    uint32_t reserved;
};
struct mdp_input_layer32 {
    uint32_t flags, pipe_ndx;
    uint8_t horz_deci, vert_deci, alpha;
    uint16_t z_order;
    uint32_t transp_mask, bg_color, blend_op, color_space;
    struct mdp_rect32 src_rect, dst_rect;
    uint32_t scale;                     /* user pointer, 0 */
    struct mdp_layer_buffer32 buffer;
    uint32_t pp_info;                   /* user pointer, 0 */
    int error_code;
    uint32_t reserved[6];
};
struct mdp_layer_commit32 {
    uint32_t version;
    uint32_t flags;
    int release_fence;
    struct mdp_rect32 left_roi, right_roi;
    uint32_t input_layers;              /* user pointer */
    uint32_t input_layer_cnt;
    uint32_t output_layer;
    int retire_fence;
    uint32_t dest_scaler, dest_scaler_cnt, frc_info, bl_level;
    uint32_t reserved[2];
    uint32_t pad[16];                   /* zeros: slack in case the vendor struct is longer */
};
#define MDP_COMMIT_VERSION_1_0  0x00010000u
#define MDP_RGB_565             0u
#define MSMFB_ATOMIC_COMMIT     _IOWR('S', 128, void *)

#endif
