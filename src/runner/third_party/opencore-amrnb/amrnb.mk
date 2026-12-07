# AMR-NB decoder (opencore-amr 0.1.6, Apache-2.0, LICENSE here; sources vendored unchanged, decoder, encoder (2026-12-07) + common parts
# only; amrnb_glue.c = the two halves of amrnb/wrapper.cpp) for the DSP stub's AMR player (dev/dsp_audio.c).  Compiled as C (-x c, like opencore's --enable-compile-c).
# Included from runner/Makefile -> build/libamrnb.a
AMRNB    := third_party/opencore-amrnb
AMRNB_G  := $(AMRNB)/opencore/codecs_v2/audio/gsm_amr
AMRNB_C  := $(AMRNB_G)/amr_nb/common/src
AMRNB_D  := $(AMRNB_G)/amr_nb/dec/src
AMRNB_E  := $(AMRNB_G)/amr_nb/enc/src
AMRNB_CFLAGS := -O2 $(ARCH) -x c -std=gnu99 -w -I$(AMRNB)/oscl -I$(AMRNB_D) -I$(AMRNB_E) \
    -I$(AMRNB_G)/amr_nb/common/include -I$(AMRNB_G)/amr_nb/dec/include -I$(AMRNB_G)/common/dec/include -I$(AMRNB)/amrnb
AMRNB_SRC := \
    $(AMRNB_C)/add.cpp \
    $(AMRNB_C)/az_lsp.cpp \
    $(AMRNB_C)/bitno_tab.cpp \
    $(AMRNB_C)/bitreorder_tab.cpp \
    $(AMRNB_C)/c2_9pf_tab.cpp \
    $(AMRNB_C)/div_s.cpp \
    $(AMRNB_C)/extract_h.cpp \
    $(AMRNB_C)/extract_l.cpp \
    $(AMRNB_C)/gains_tbl.cpp \
    $(AMRNB_C)/gc_pred.cpp \
    $(AMRNB_C)/get_const_tbls.cpp \
    $(AMRNB_C)/gmed_n.cpp \
    $(AMRNB_C)/gray_tbl.cpp \
    $(AMRNB_C)/grid_tbl.cpp \
    $(AMRNB_C)/int_lpc.cpp \
    $(AMRNB_C)/inv_sqrt.cpp \
    $(AMRNB_C)/inv_sqrt_tbl.cpp \
    $(AMRNB_C)/l_deposit_h.cpp \
    $(AMRNB_C)/l_deposit_l.cpp \
    $(AMRNB_C)/log2.cpp \
    $(AMRNB_C)/log2_norm.cpp \
    $(AMRNB_C)/log2_tbl.cpp \
    $(AMRNB_C)/lsfwt.cpp \
    $(AMRNB_C)/l_shr_r.cpp \
    $(AMRNB_C)/lsp_az.cpp \
    $(AMRNB_C)/lsp.cpp \
    $(AMRNB_C)/lsp_lsf.cpp \
    $(AMRNB_C)/lsp_lsf_tbl.cpp \
    $(AMRNB_C)/lsp_tab.cpp \
    $(AMRNB_C)/mult_r.cpp \
    $(AMRNB_C)/negate.cpp \
    $(AMRNB_C)/norm_l.cpp \
    $(AMRNB_C)/norm_s.cpp \
    $(AMRNB_C)/overflow_tbl.cpp \
    $(AMRNB_C)/ph_disp_tab.cpp \
    $(AMRNB_C)/pow2.cpp \
    $(AMRNB_C)/pow2_tbl.cpp \
    $(AMRNB_C)/pred_lt.cpp \
    $(AMRNB_C)/q_plsf_3.cpp \
    $(AMRNB_C)/q_plsf_3_tbl.cpp \
    $(AMRNB_C)/q_plsf_5.cpp \
    $(AMRNB_C)/q_plsf_5_tbl.cpp \
    $(AMRNB_C)/q_plsf.cpp \
    $(AMRNB_C)/qua_gain_tbl.cpp \
    $(AMRNB_C)/reorder.cpp \
    $(AMRNB_C)/residu.cpp \
    $(AMRNB_C)/round.cpp \
    $(AMRNB_C)/set_zero.cpp \
    $(AMRNB_C)/shr.cpp \
    $(AMRNB_C)/shr_r.cpp \
    $(AMRNB_C)/sqrt_l.cpp \
    $(AMRNB_C)/sqrt_l_tbl.cpp \
    $(AMRNB_C)/sub.cpp \
    $(AMRNB_C)/syn_filt.cpp \
    $(AMRNB_C)/weight_a.cpp \
    $(AMRNB_C)/window_tab.cpp \
    $(AMRNB_D)/agc.cpp \
    $(AMRNB_D)/amrdecode.cpp \
    $(AMRNB_D)/a_refl.cpp \
    $(AMRNB_D)/b_cn_cod.cpp \
    $(AMRNB_D)/bgnscd.cpp \
    $(AMRNB_D)/c_g_aver.cpp \
    $(AMRNB_D)/d1035pf.cpp \
    $(AMRNB_D)/d2_11pf.cpp \
    $(AMRNB_D)/d2_9pf.cpp \
    $(AMRNB_D)/d3_14pf.cpp \
    $(AMRNB_D)/d4_17pf.cpp \
    $(AMRNB_D)/d8_31pf.cpp \
    $(AMRNB_D)/dec_amr.cpp \
    $(AMRNB_D)/dec_gain.cpp \
    $(AMRNB_D)/dec_input_format_tab.cpp \
    $(AMRNB_D)/dec_lag3.cpp \
    $(AMRNB_D)/dec_lag6.cpp \
    $(AMRNB_D)/d_gain_c.cpp \
    $(AMRNB_D)/d_gain_p.cpp \
    $(AMRNB_D)/d_plsf_3.cpp \
    $(AMRNB_D)/d_plsf_5.cpp \
    $(AMRNB_D)/d_plsf.cpp \
    $(AMRNB_D)/dtx_dec.cpp \
    $(AMRNB_D)/ec_gains.cpp \
    $(AMRNB_D)/ex_ctrl.cpp \
    $(AMRNB_D)/if2_to_ets.cpp \
    $(AMRNB_D)/int_lsf.cpp \
    $(AMRNB_D)/lsp_avg.cpp \
    $(AMRNB_D)/ph_disp.cpp \
    $(AMRNB_D)/post_pro.cpp \
    $(AMRNB_D)/preemph.cpp \
    $(AMRNB_D)/pstfilt.cpp \
    $(AMRNB_D)/qgain475_tab.cpp \
    $(AMRNB_D)/sp_dec.cpp \
    $(AMRNB_D)/wmf_to_ets.cpp
# AMR-NB encoder (el71-native 2026-12-07: stub-path voice recorder, dev/dsp_audio.c), opencore-amr 0.1.6 enc/src unchanged
AMRNB_SRC += $(AMRNB_E)/amrencode.cpp $(AMRNB_E)/autocorr.cpp $(AMRNB_E)/c1035pf.cpp $(AMRNB_E)/c2_11pf.cpp $(AMRNB_E)/c2_9pf.cpp $(AMRNB_E)/c3_14pf.cpp $(AMRNB_E)/c4_17pf.cpp $(AMRNB_E)/c8_31pf.cpp $(AMRNB_E)/calc_cor.cpp $(AMRNB_E)/calc_en.cpp $(AMRNB_E)/cbsearch.cpp $(AMRNB_E)/cl_ltp.cpp $(AMRNB_E)/cod_amr.cpp $(AMRNB_E)/convolve.cpp $(AMRNB_E)/cor_h.cpp $(AMRNB_E)/cor_h_x2.cpp $(AMRNB_E)/cor_h_x.cpp $(AMRNB_E)/corrwght_tab.cpp $(AMRNB_E)/div_32.cpp $(AMRNB_E)/dtx_enc.cpp $(AMRNB_E)/enc_lag3.cpp $(AMRNB_E)/enc_lag6.cpp $(AMRNB_E)/enc_output_format_tab.cpp $(AMRNB_E)/ets_to_if2.cpp $(AMRNB_E)/ets_to_wmf.cpp $(AMRNB_E)/g_adapt.cpp $(AMRNB_E)/gain_q.cpp $(AMRNB_E)/g_code.cpp $(AMRNB_E)/g_pitch.cpp $(AMRNB_E)/hp_max.cpp $(AMRNB_E)/inter_36.cpp $(AMRNB_E)/inter_36_tab.cpp $(AMRNB_E)/l_abs.cpp $(AMRNB_E)/lag_wind.cpp $(AMRNB_E)/lag_wind_tab.cpp $(AMRNB_E)/l_comp.cpp $(AMRNB_E)/levinson.cpp $(AMRNB_E)/l_extract.cpp $(AMRNB_E)/lflg_upd.cpp $(AMRNB_E)/l_negate.cpp $(AMRNB_E)/lpc.cpp $(AMRNB_E)/ol_ltp.cpp $(AMRNB_E)/pitch_fr.cpp $(AMRNB_E)/pitch_ol.cpp $(AMRNB_E)/p_ol_wgh.cpp $(AMRNB_E)/pre_big.cpp $(AMRNB_E)/pre_proc.cpp $(AMRNB_E)/prm2bits.cpp $(AMRNB_E)/qgain475.cpp $(AMRNB_E)/qgain795.cpp $(AMRNB_E)/q_gain_c.cpp $(AMRNB_E)/q_gain_p.cpp $(AMRNB_E)/qua_gain.cpp $(AMRNB_E)/s10_8pf.cpp $(AMRNB_E)/set_sign.cpp $(AMRNB_E)/sid_sync.cpp $(AMRNB_E)/sp_enc.cpp $(AMRNB_E)/spreproc.cpp $(AMRNB_E)/spstproc.cpp $(AMRNB_E)/ton_stab.cpp $(AMRNB_E)/vad1.cpp

AMRNB_OBJ := $(patsubst $(AMRNB)/%.cpp,build/amrnb/%.o,$(AMRNB_SRC)) build/amrnb/amrnb_glue.o
AMRNB_LIB := build/libamrnb.a

build/amrnb/%.o: $(AMRNB)/%.cpp
	@mkdir -p $(dir $@)
	@$(CC) $(AMRNB_CFLAGS) -c -o $@ $<

build/amrnb/amrnb_glue.o: $(AMRNB)/amrnb_glue.c
	@mkdir -p $(dir $@)
	@$(CC) $(AMRNB_CFLAGS) -c -o $@ $<

$(AMRNB_LIB): $(AMRNB_OBJ)
	$(CROSS)ar rcs $@ $^
