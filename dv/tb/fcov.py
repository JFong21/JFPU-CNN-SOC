"""Functional coverage model for the CNN SoC, as plain-Python covergroups.

Every bin of every block is enumerated up front in ALL_BINS, so a hole is a bin
with a zero count, never a bin nobody thought to name. Tests call cov().hit(name)
and cov().save() at the end. Each cocotb run writes build/fcov/<run>.json (the run
name comes from the FCOV_RUN environment variable that dv/Makefile sets), and
scripts/func_report.py merges them and scores the union against ALL_BINS.

Groups (the first field of a bin name):
    bus    interconnect decode: every slave read and write, every window's first and
           last word, the hole above every window, the 8 empty slots, back-to-back
           pairs between targets
    gpio   every register both ways, every write lane set, button press / release /
           bounce / sticky clear, every 7-seg digit lit and blanked, every glyph
    uart   RX byte classes, baud error, glitch, framing error, break, FIFO full,
           overrun set / clear, TX full / drop / idle, every legal STATUS value
    rom    first / last / past-the-end words, writes dropped
    csr    accelerator CSRs: every register both ways, writes while BUSY, START while
           BUSY, SOFT_RST idle / busy / in every engine state, STATUS values
    accel  layer runs: every rejection cause, modes, directions, partial widths and
           column tiles, kernel extremes, the legal boundaries of every size check,
           requant extremes, saturation
    soc    integration crosses only the fabric and firmware tests can reach
    ddr    the detector's weights in DDR2: the weight ring's hits, misses and wraps, write
           combining, readback, the bridge and the MIG model's stalls, the UART weight commands
"""

import collections
import json
import os

SLAVES = ['gpio', 'csr', 'act0', 'act1', 'wbuf', 'rom', 'bias', 'uart']
WIN_BITS = [12, 12, 13, 13, 13, 17, 8, 8]
WIN_BITS_BIG = [12, 12, 16, 16, 19, 20, 11, 8, 8, 12]  # the detector build (soc_pkg WIN_BITS_BIG, 8x16: 512 KB weights)
SLAVES_BIG = SLAVES + ['snd', 'sar']                # slot 8 the sound tracker, slot 9 the SAR payload I/O: detector build only
TARGETS = SLAVES + ['default']

GPIO_REGS = ['leds', 'cycles', 'seg7', 'blank', 'switches', 'buttons', 'scratch', 'console',
             'unmapped']
CSR_RW = ['shape_in', 'shape_k', 'mode', 'w_base', 'b_base', 'req_m', 'req_cfg']
ERR_CAUSES = ['kh0', 'kw0', 'c0', 'cout0', 'kh_gt_h', 'kw_gt_w', 'in_big', 'w_end', 'b_end',
              'same_buf', 'out_big', 'raw_not_1x1', 'raw_cout_gt16']
LATE_MEMS = ['act0', 'act1', 'wbuf', 'bias', 'video']     # BIG: bus reads acked on the 2nd cycle
ENGINE_STATES = ['CFG1', 'CFG2', 'CFG3', 'CHECK', 'BIAS', 'LOAD', 'FEED', 'WAIT', 'DRAIN', 'FLUSH']
PIPE_STATES = ['PAD', 'PUSH']                   # accel_engine PIPE=1 only (the detector build)


def _uart_status_bins():
    out = []
    for v in range(16):
        if v & 2 and v & 8:          # TX_FULL and TX_IDLE at once is impossible
            continue
        out.append(f'uart:status:{v:x}')
    return out


def _bins():
    b = []
    # ---- bus ----
    for s in SLAVES:
        b += [f'bus:{s}:r', f'bus:{s}:w', f'bus:{s}:first', f'bus:{s}:last', f'bus:{s}:hole']
    b += [f'bus:empty_slot:{i:x}' for i in range(8, 16)]
    b += ['bus:default:r', 'bus:default:w', 'bus:stb_without_cyc']
    b += [f'bus:b2b:{a}:{c}' for a in TARGETS for c in TARGETS]
    # ---- gpio ----
    for r in GPIO_REGS:
        b += [f'gpio:{r}:r', f'gpio:{r}:w']
    b += [f'gpio:wsel:{s:x}' for s in range(1, 16)]
    for i in range(5):
        b += [f'gpio:btn{i}:press', f'gpio:btn{i}:release', f'gpio:btn{i}:bounce',
              f'gpio:btn{i}:sticky_clear']
    b += ['gpio:sticky_clear_wrong_lane']
    b += [f'gpio:digit{i}:lit' for i in range(8)] + [f'gpio:digit{i}:blank' for i in range(8)]
    b += [f'gpio:glyph:{h:x}' for h in range(16)]
    b += ['gpio:sw:all_ones', 'gpio:sw:all_zeros', 'gpio:cycles:monotonic']
    # ---- uart ----
    b += ['uart:rx:zero', 'uart:rx:ff', 'uart:rx:other', 'uart:rx:slow', 'uart:rx:fast',
          'uart:rx:nominal', 'uart:rx:glitch', 'uart:rx:framing', 'uart:rx:break',
          'uart:rx:back_to_back', 'uart:rx:fifo_full', 'uart:rx:overrun_set',
          'uart:rx:overrun_clear', 'uart:rx:overrun_keep', 'uart:rx:read_empty',
          'uart:rx:data_after_overrun', 'uart:rx:unmapped_read',
          'uart:tx:full', 'uart:tx:drop', 'uart:tx:idle', 'uart:tx:sel0_ignored',
          'uart:tx:back_to_back', 'uart:txrx:concurrent',
          'uart:irq:rx', 'uart:irq:tx', 'uart:irq:rx_pop_last', 'uart:irq:en_off', 'uart:irq:tx_past_half']
    b += _uart_status_bins()
    # ---- rom ----
    b += ['rom:first', 'rom:last', 'rom:past_end', 'rom:write_dropped', 'rom:img_first',
          'rom:img_last', 'rom:img_boundary']
    # ---- csr ----
    for r in CSR_RW:
        b += [f'csr:{r}:w', f'csr:{r}:r', f'csr:{r}:w_busy']
    b += ['csr:status:r', 'csr:run_cycles:r', 'csr:ctrl:start', 'csr:ctrl:soft_rst',
          'csr:ctrl:start_and_soft_rst', 'csr:ctrl:zero', 'csr:unmapped:r', 'csr:unmapped:w',
          'csr:start_busy', 'csr:soft_rst_idle', 'csr:soft_rst_after_err']
    b += [f'csr:score{i}:r' for i in range(16)]
    b += [f'csr:soft_rst_in:{s}' for s in ENGINE_STATES]
    b += ['csr:status:idle', 'csr:status:busy', 'csr:status:done', 'csr:status:done_err',
          'csr:back_to_back_runs']
    # ---- accel ----
    b += [f'accel:err:{c}' for c in ERR_CAUSES] + ['accel:err:multi']
    b += ['accel:mode:raw', 'accel:mode:requant', 'accel:dir:0to1', 'accel:dir:1to0',
          'accel:raw:buf1']
    b += [f'accel:width:{w}' for w in range(1, 9)]
    b += ['accel:nt:1', 'accel:nt:2', 'accel:nt:3plus', 'accel:cout_partial', 'accel:cout_full',
          'accel:k:1', 'accel:k:ge256', 'accel:kernel:1x1', 'accel:kernel:wide',
          'accel:kernel:tall', 'accel:kernel:ge8', 'accel:out:1x1', 'accel:out:1row',
          'accel:in:max', 'accel:out:max', 'accel:w_end:max', 'accel:b_end:max',
          'accel:raw:cout16', 'accel:relu:0', 'accel:relu:1', 'accel:s:0', 'accel:s:31',
          'accel:m:0', 'accel:m:max', 'accel:sat:hi', 'accel:sat:lo', 'accel:sat:relu0',
          'accel:after_abort', 'accel:after_err', 'accel:run_cycles']
    # ---- soc ----
    b += ['soc:poll_while_busy', 'soc:uart_during_run', 'soc:gpio_during_run',
          'soc:rom_during_run', 'soc:default_during_run', 'soc:rom_to_act', 'soc:reset_mid_run',
          'soc:reset_mid_uart', 'soc:fw:byte_lanes', 'soc:fw:half_lanes', 'soc:fw:layer',
          'soc:fw:raw', 'soc:fw:err', 'soc:fw:soft_rst', 'soc:fw:uart_loop', 'soc:fw:default',
          'soc:fw:rom']
    # ---- big: the detector build's accelerator (test_accel_big) ----
    b += [f'big:layer:{n}' for n in DET_LAYERS]
    b += [f'big:mode:st{s}_pad{p}' for s in (0, 1) for p in (0, 1)]
    b += [f'big:width:{w}' for w in range(1, 9)]
    b += ['big:in:max', 'big:out:max', 'big:w_end:max', 'big:b_end:max', 'big:pad:1x1_in',
          'big:h:255', 'big:w:255', 'big:nt:3plus', 'big:back_to_back', 'big:soft_rst_mid_run',
          'big:mem:act0', 'big:mem:act1', 'big:mem:wbuf', 'big:mem:bias',
          'big:mem:adr_between_reads', 'big:k:max', 'big:out:255x255', 'big:cout:255']
    # PIPE=1 (pe_array_pipe): SOFT_RST in each state of the pipelined schedule, and while a
    # drain runs on its own after the FSM has moved on (FLUSH or the next tile's FEED)
    b += [f'big:soft_rst_in:{s}' for s in ('BIAS', 'LOAD', 'FEED', 'PAD', 'PUSH', 'FLUSH')]
    b += ['big:soft_rst:draining', 'big:pad', 'big:no_pad']
    b += [f'big:err:{c}' for c in ('pad_not_3x3', 'kh_gt_h', 'in_big', 'out_big', 'w_end', 'b_end')]
    # ---- zs: zero skipping in the detector build (accel_engine ZSKIP, MODE[5]; guide 30) ----
    b += ['zs:mode:on', 'zs:mode:off'] + [f'zs:input:{k}' for k in ('dense', 'sparse', 'zero', 'blocks', 'golden')]
    b += ['zs:tile:all_zero', 'zs:tile:first_slot_zero', 'zs:slot:part', 'zs:stride2:two_reads',
          'zs:kw:gt3', 'zs:nt:change', 'zs:fewer_cycles', 'zs:det_layers',
          'zs:ddr:stall_overlap']
    b += [f'zs:soft_rst_in:{s}' for s in ('BIAS', 'FEED', 'PUSH', 'FLUSH')]
    # ---- eth: video_eth (test_video_eth) ----
    b += ['eth:video:frame', 'eth:video:back_to_back_frames', 'eth:video:padded_packet',
          'eth:video:last_byte', 'eth:video:straddles_end', 'eth:video:past_end',
          'eth:video:new_id_restarts', 'eth:video:id_0', 'eth:video:id_ffff',
          'eth:video:duplicate', 'eth:video:while_held', 'eth:video:runt']
    b += [f'eth:not_video:{w}' for w in ('type_hi', 'type_lo', 'proto', 'port_hi', 'port_lo',
                                          'magic_v', 'magic_f', 'udp_len')]
    b += ['eth:rx:other', 'eth:rx:held', 'eth:rx:release', 'eth:rx:bad_fcs_video',
          'eth:rx:bad_fcs_other', 'eth:rx:tiny', 'eth:rx:false_carrier', 'eth:rx:toggling_dv',
          'eth:rx:min_gap', 'eth:rx:over_2k', 'eth:rx:over_4k', 'eth:rx:reset_mid_frame']
    b += ['eth:tx:len0', 'eth:tx:padded', 'eth:tx:60', 'eth:tx:61', 'eth:tx:max',
          'eth:tx:write_while_busy', 'eth:tx:back_to_back', 'eth:tx:reset_mid_frame',
          'eth:tx:during_rx', 'eth:tx:loopback']
    b += [f'eth:reg:{r}:r' for r in ('status', 'frame_id', 'rx_len', 'tx_len', 'phy', 'count',
                                     'unmapped')]
    b += ['eth:reg:clear_frame', 'eth:reg:clear_rx', 'eth:reg:phy_bits', 'eth:reg:mdio_in']
    b += [f'eth:mem:{m}:{p}' for m in ('frame', 'rx', 'tx') for p in ('first', 'last')]
    b += ['eth:mem:byte_lanes', 'eth:mem:rx_write_dropped', 'eth:mem:adr_between_reads']
    b += ['eth:video:same_id_again', 'eth:video:sender_with_chatter', 'eth:video:single_packet_frame',
          'eth:video:overshoot_sticks', 'eth:video:over_64k', 'eth:video:df_set',
          'eth:video:truncated_datagram', 'eth:video:bad_then_resent',
          'eth:video:short_ulen_mid_frame']
    b += [f'eth:not_video:{w}' for w in ('ihl', 'frag_mf', 'frag_off_hi', 'frag_off_lo', 'arp', 'mdns',
                                          'ipv6')]
    b += ['eth:rx:short_preamble', 'eth:rx:long_preamble', 'eth:rx:gap_min',
          'eth:rx:count_wrap_good', 'eth:rx:count_wrap_bad', 'eth:rx:release_mid_frame']
    b += [f'eth:rx:reset_in:{s}' for s in ('PRE', 'DATA', 'DRAIN')]
    b += [f'eth:tx:reset_in:{s}' for s in ('FETCH', 'PRE', 'BODY', 'FCS', 'GAP')]
    b += ['eth:reg:src:r', 'eth:reg:hole:r', 'eth:reg:set_wins_rx', 'eth:reg:set_wins_frame', 'eth:reg:phy_all_bits']
    b += ['eth:clk:100', 'eth:clk:50']
    # ---- vga: vga_overlay (test_vga_overlay) ----
    b += ['vga:frame', 'vga:timing', 'vga:frame_change', 'vga:rect:random', 'vga:fetch:stolen',
          'vga:underrun:set', 'vga:underrun:clear', 'vga:commit:not_shown_before',
          'vga:commit:applied', 'vga:commit:double', 'vga:reg:lanes', 'vga:reg:rects',
          'vga:reg:hole', 'vga:reg:status']
    b += [f'vga:rect:{r}' for r in ('border', 'single_pixel', 'empty_x', 'empty_y', 'fill', 'overlap',
                                    'clipped', 'disabled', 'full_screen')]
    b += [f'vga:rect{i}:drawn' for i in range(8)]
    # ---- cam: cam_dvp (test_cam_dvp) ----
    b += ['cam:qqvga', 'cam:run:repeat', 'cam:reg:size', 'cam:qvga_decim', 'cam:swap', 'cam:arm',
          'cam:arm:with_run', 'cam:arm:short_retry', 'cam:short:lines', 'cam:short:bytes', 'cam:oversize', 'cam:oversize_decim',
          'cam:fast:set', 'cam:fast:clear', 'cam:start_mid_frame', 'cam:stop_mid_frame',
          'cam:reg:ctrl', 'cam:xclk', 'cam:reg:sccb', 'cam:reg:hole', 'cam:saturate:bytes',
          'cam:saturate:lines', 'cam:short:saturate']
    b += [f'cam:pclk:{r}' for r in ('12m5', '12m', 'odd', '6m')]
    # ---- vsys: video_sys (test_video_sys) ----
    b += [f'vsys:decode:{d}' for d in ('vga', 'cam', 'eth_hole', 'alias')]
    b += ['vsys:cam:frame_ready', 'vsys:cam:on_screen', 'vsys:own:off', 'vsys:own:on',
          'vsys:own:cam_counts', 'vsys:vga:cam_writing', 'vsys:vga:eth_writing']
    b += [f'vga:mode:{m}' for m in ('off', 'bg', 'bars', 'bars_over_frame', 'frame_no_video', 'frame')]
    b += [f'eth:fsm:rx:{t}' for t in ('IDLE>IDLE', 'IDLE>PRE', 'PRE>PRE', 'PRE>IDLE', 'PRE>DATA',
                                       'DATA>DATA', 'DATA>DRAIN', 'DRAIN>IDLE')]
    b += [f'eth:fsm:tx:{t}' for t in ('IDLE>IDLE', 'IDLE>FETCH', 'FETCH>PRE', 'PRE>PRE', 'PRE>BODY',
                                       'BODY>BODY', 'BODY>FCS', 'FCS>FCS', 'FCS>GAP', 'GAP>GAP',
                                       'GAP>IDLE')]
    # ---- det: the detector SoC running fw/detect.c (test_det_soc) ----
    b += ['det:boot', 'det:arp', 'det:arp_other_ip', 'det:eth_frame', 'det:eth_back_to_back',
          'det:uart:ping', 'det:uart:frame', 'det:uart:bad_sum', 'det:uart:timeout',
          'det:uart:unknown', 'det:uart:mdio']
    # ---- the detector build (BIG): bus map and the one-access-late memories ----
    for s in SLAVES_BIG:
        b += [f'bus_big:{s}:r', f'bus_big:{s}:w', f'bus_big:{s}:first', f'bus_big:{s}:last',
              f'bus_big:{s}:hole']
    b += ['bus_big:default:r', 'bus_big:default:w']
    for m in LATE_MEMS:
        b += [f'big:{m}:{k}' for k in ('b2b', 'gap', 'other', 'after_write', 'byte_write',
                                        'survives_regs')]
    b += ['big:video:rx_ram', 'big:imm:csr', 'big:imm:gpio', 'big:imm:uart', 'big:imm:video_regs']
    for s in SLAVES_BIG:
        b += [f'big:map:{s}:first', f'big:map:{s}:last', f'big:map:{s}:hole']
    b += ['big:map:empty_slot', 'big:random']
    # ---- the sound tracker (dv/tests/test_snd_track.py) ----
    b += [f'snd:reg:{a:02x}' for a in (0x00, 0x14, 0x20, 0x28, 0x2C, 0x40, 0x4C, 0x50, 0x54, 0x58,
                                        0x5C, 0x60, 0x64)]
    b += [f'snd:stp:{k}' for k in ('move', 'moved_block', 'limit', 'home_down', 'home_up',
                                    'polarity', 'home_fail', 'set_pos', 'fast')]
    b += ['snd:unmapped', 'snd:block', 'snd:peak_kept', 'snd:peak_clear', 'snd:peak_stale_clear', 'snd:peak_clear_same_clock', 'snd:moved_block']
    b += ['track_soc:swing', 'track_soc:off', 'track_soc:ring_home', 'track_soc:ring_swing', 'track_soc:ring_off']
    b += ['sar_soc:heartbeat', 'sar_soc:finds', 'sar_soc:arm', 'sar_soc:drop', 'sar_soc:drop_refused',
          'sar_soc:beacon', 'sar_soc:config', 'sar_soc:not_ours', 'sar_soc:bench',
          'sar_soc:zoom2_sweep', 'sar_soc:zoom2_finds', 'sar_soc:zoom4_sweep',
          'sar_soc:voice_plan', 'sar_soc:voice_alert', 'sar_soc:link_flood', 'sar_soc:day_no_heat_alone']
    # ---- sar: the search-and-rescue payload slot on its own (test_sar_io) ----
    b += [f'sar:{k}' for k in ('regs', 'vd:regs', 'th:clean', 'th:off', 'th:after_error', 'th:crc',
                               'th:order', 'th:partial_frame', 'mav', 'mav_irq', 'drop:refused_unsafe',
                               'drop:refused_key', 'drop:fire_unarmed', 'drop:fire', 'drop:closes',
                               'drop:timeout', 'drop:disarm', 'drop:safe', 'beacon')]
    # ---- cam_soc: fw/detect.c's smart camera and people counter on the SoC (test_cam_soc) ----
    b += [f'cam_soc:{k}' for k in ('cmd:status', 'cmd:errors', 'cmd:line', 'cmd:period', 'cmd:host',
                                   'eth:boxes', 'cross:in', 'cross:out', 'btn:zero', 'btn:line',
                                   'cam:start', 'cam:boxes', 'cam:stop', 'zone:alarm', 'zone:quiet',
                                   'zone:none', 'reset:mid_run', 'reset:recovers')]
    # ---- camtrack_soc: the sound tracker and the camera together (test_camtrack_soc) ----
    b += [f'camtrack_soc:{k}' for k in ('front_empty', 'swing', 'centred', 'magenta', 'follow', 'off')]
    b += [f'snd:servo:{k}' for k in ('on', 'slew_up', 'slew_down', 'clamp', 'lo_gt_hi', 'off_mid_pulse')]
    b += xstp_bins()
    b += xsnd_bins()
    # ---- the board tops: clocking, reset, pins (dv/tests/test_board.py) ----
    b += [f'board:{k}' for k in ('por_until_lock', 'direct_clock', 'mmcm_clock', 'sync_release',
                                 'sw_to_led', 'seg7', 'buttons', 'uart_echo', 'btn_reset_async',
                                 'run_after_reset', 'btn_reset_pulse', 'lock_loss', 'det:refclk',
                                 'det:phy_pins', 'det:mdio_in', 'det:rmii_tx')]
    # the detector top's other pins (dv/tests/test_board_pins.py)
    b += [f'board:pins:{k}' for k in ('alarm', 'cam_power', 'sccb_read', 'sccb_write', 'cam_pixels',
                                      'vga_sync', 'vga_frame', 'vga_rects', 'pdm_clk', 'pdm_dat0',
                                      'pdm_dat1', 'pdm_dat2', 'pdm_dat3', 'servo', 'stepper',
                                      'stp_home', 'lepton', 'mav_tx', 'mav_rx', 'drop_safe',
                                      'drop_release', 'strobe', 'siren')]
    # ---- the firmware's UART protocol, PC side (scripts/uart_proto_sim.py) ----
    b += [f'proto:det:{k}' for k in ('ping', 'unknown', 'phy_read', 'frame_ok', 'frame_twice',
                                     'err_cksum', 'after_err', 'err_timeout_frame', 'err_timeout_sum',
                                     'err_timeout_m', 'busy_queue', 'overrun_before_frame_ignored',
                                     'host_link', 'err_overrun', 'after_overrun', 'end')]
    b += [f'proto:mnist:{k}' for k in ('ping', 'unknown', 'image_ok', 'err_cksum', 'err_timeout_image',
                                       'err_timeout_sum', 'after_err', 'busy_queue',
                                       'overrun_before_frame_ignored', 'err_overrun', 'after_overrun',
                                       'end')]
    # ---- ddr: the detector's weights in DDR2 (wcache, ddr_bridge, the MIG model; guide 22) ----
    b += ddr_bins()
    return b


def ddr_bins():
    """The weight ring (rtl/accel/wcache.sv) and the DDR2 path behind it (test_wcache,
    test_accel_big with ACCEL_DDR=1, the uart-proto weight commands)"""
    b = [f'ddr:req:{k}' for k in ('hit_ready', 'hit_waited', 'miss_start', 'miss_back', 'miss_far',
                                   'wraps', 'len_max', 'ahead_in_reach', 'during_fill')]
    b += [f'ddr:wr:{k}' for k in ('full_line', 'partial', 'word_change', 'idle_flush', 'ovf',
                                  'ovf_clear', 'invalidates', 'then_fill_sees_it')]
    b += [f'ddr:rb:{k}' for k in ('read', 'restart', 'after_write', 'while_filling')]
    b += [f'ddr:link:{k}' for k in ('reset_inflight', 'before_calib', 'stall_cmd', 'stall_wdf',
                                    'refresh', 'row_miss', 'space_end')]
    b += [f'ddr:big:{k}' for k in ('layers', 'random', 'k_ring_err', 'soft_rst', 'stall_exact')]
    b += [f'ddr:proto:{k}' for k in ('load', 'err_range', 'err_cksum', 'golden_again',
                                     'golden_bad_weights', 'restore')]
    return b


# ---- crossed coverage of the stepper pan drive (dv/tests/test_stepper.py xsampler) ----
XSTP_PHASES = ['idle', 'turn', 'accel', 'cruise', 'brake', 'crawl', 'home']
XSTP_EVENTS = [None, 'tgt_ahead', 'tgt_behind', 'tgt_near', 'limit', 'en_off', 'home_go',
               'set_pos', 'speed']
XSTP_ENDS = ['arrived', 'at_limit', 'en_off']
XSTP_HOMED = ['closed', 'found', 'fail', 'en_off']


def xstp_bins():
    """phase x input event (tgt_near only exists while really moving at speed), end of a move x
    DIR, the profile of an arrived move x DIR, homing outcome x direction x started while moving.
    Profiles: cap = vmax above the pulse-timing cap, peak = reached vlim, flat = acc >= vlim
    (no ramp). flat needs peak (it starts at vlim) and can't be capped (acc is 16 bits)."""
    b = [f'xstp:ph_ev:{p}:{e}' for p in XSTP_PHASES for e in XSTP_EVENTS[1:]
         if not (e == 'tgt_near' and p in ('idle', 'turn', 'home'))]
    b += [f'xstp:end:{r}:{d}' for r in XSTP_ENDS for d in ('down', 'up')]
    b += [f'xstp:prof:{p}:{d}' for p in ('ramp', 'ramp_peak', 'flat', 'cap_ramp', 'cap_ramp_peak')
          for d in ('down', 'up')]
    b += [f'xstp:home:{o}:{d}:{m}' for o in XSTP_HOMED for d in ('down', 'up')
          for m in ('stopped', 'moving')]
    return b


def xstp_name(code):
    """the bin for one x_code of dv/tb/stepper_tb.sv (or None: a profile that isn't a bin)"""
    kind, a, b, c = code >> 12 & 15, code >> 8 & 15, code >> 4 & 15, code & 15
    if kind == 1:
        return f'xstp:ph_ev:{XSTP_PHASES[b]}:{XSTP_EVENTS[a]}'
    d = 'up' if b & 1 else 'down'
    if kind == 2:
        return f'xstp:end:{XSTP_ENDS[a]}:{d}'
    if kind == 3:
        return f'xstp:home:{XSTP_HOMED[a]}:{d}:{"moving" if c & 1 else "stopped"}'
    raise ValueError(hex(code))


def xstp_prof(code):
    """the profile bin of a move that arrived (kind 2, why 0), or None if vmax/acc changed
    during it (then it has no one profile)"""
    if code >> 3 & 1:
        return None
    cap, peak, flat = code >> 2 & 1, code >> 1 & 1, code & 1
    d = 'up' if code >> 4 & 1 else 'down'
    name = 'flat' if flat else ('cap_' if cap else '') + ('ramp_peak' if peak else 'ramp')
    return f'xstp:prof:{name}:{d}'


# ---- crossed coverage of the sound tracker's bus side and its servo (test_snd_track.py) ----
XSND_STP_REGS = {0x10: 'ctrl', 0x12: 'pos', 0x13: 'tgt', 0x14: 'vmax', 0x15: 'acc', 0x16: 'lo',
                 0x17: 'hi', 0x18: 'vhome', 0x19: 'hmax'}            # + 'home': CTRL with [1]
XSND_SRV_REGS = {0x00: 'ctrl', 0x08: 'tgt', 0x0A: 'step', 0x0B: 'lim'}
XSND_WREGS = {0x00: 'ctrl', 0x03: 'peak', 0x05: 'pow_idx', 0x08: 'srv_tgt', 0x0A: 'srv_step',
              0x0B: 'srv_lim', 0x10: 'stp_ctrl', 0x12: 'stp_pos', 0x13: 'stp_tgt',
              0x14: 'stp_vmax', 0x15: 'stp_acc', 0x16: 'stp_lo', 0x17: 'stp_hi',
              0x18: 'stp_vhome', 0x19: 'stp_hmax'}


def xsnd_bins():
    """stepper register write x the drive's state; servo register write x servo moving; every
    writable register x whole-word / partial byte selects; each servo period: the step it took
    x how (jump with STEP 0 / a slew-limited part / the final part), x where the target sits
    (inside, clamped low, clamped high, lo > hi), x the output on or off; each block end, for
    the line and the ring: PEAK first / taken by a louder block / kept over a quieter one, or
    the block was heard moving (servo / stepper / both) x PEAK valid or empty."""
    b = [f'xsnd:wr:stp:{r}:{st}' for r in list(XSND_STP_REGS.values()) + ['home']
         for st in ('idle', 'moving', 'homing')]
    b += [f'xsnd:wr:srv:{r}:{st}' for r in XSND_SRV_REGS.values() for st in ('idle', 'moving')]
    b += [f'xsnd:sel:{r}:{k}' for r in XSND_WREGS.values() for k in ('full', 'partial')]
    b += [f'xsnd:srv:step:{d}:{h}' for d in ('up', 'down') for h in ('jump', 'part', 'final')]
    b += ['xsnd:srv:step:hold']
    b += [f'xsnd:srv:clamp:{c}:{d}' for c in ('in', 'lo', 'hi', 'lo_gt_hi')
          for d in ('up', 'down', 'hold')]
    b += [f'xsnd:srv:en:{e}:{d}' for e in ('off', 'on') for d in ('up', 'down', 'hold')]
    for arr in ('line', 'ring'):
        b += [f'xsnd:blk:{arr}:{k}' for k in ('first', 'louder', 'quieter')]
        b += [f'xsnd:blk:{arr}:moved_{m}:{v}' for m in ('servo', 'stepper', 'both')
              for v in ('valid', 'empty')]
    return b


# the detector's layers (ml/det_netdef.py _NET), named here so fcov needs no numpy
DET_LAYERS = ['c1', 'c2', 'c3', 'c4', 'c5', 'c6', 'c7', 'head']


ALL_BINS = _bins()
_ALL = set(ALL_BINS)
assert len(_ALL) == len(ALL_BINS), 'duplicate bin names'


class Coverage:
    def __init__(self, run):
        self.run = run
        self.bins = collections.Counter()
        self.unknown = set()

    def hit(self, name, n=1):
        if name not in _ALL:
            self.unknown.add(name)
            return
        self.bins[name] += n

    def save(self, path=None):
        path = path or os.path.join(os.environ.get('FCOV_DIR', 'build/fcov'), f'{self.run}.json')
        os.makedirs(os.path.dirname(path), exist_ok=True)
        old = {}
        if os.path.exists(path):          # several tests of one module share the file
            with open(path) as f:
                old = json.load(f).get('bins', {})
        merged = collections.Counter(old)
        merged.update(self.bins)
        self.bins.clear()
        with open(path, 'w') as f:
            json.dump({'run': self.run, 'bins': dict(merged),
                       'unknown': sorted(self.unknown)}, f, indent=1, sort_keys=True)
        assert not self.unknown, f'bins not in fcov.ALL_BINS: {sorted(self.unknown)}'


_cov = None


def cov():
    """The run's one Coverage object."""
    global _cov
    if _cov is None:
        _cov = Coverage(os.environ.get('FCOV_RUN', 'adhoc'))
    return _cov


def bus_target(adr, big=False):
    """The slave name (or 'default') a 32-bit address decodes to, and the
    position class: 'first', 'last', 'hole', 'empty_slot' or ''. big: the BIG map."""
    wb = WIN_BITS_BIG if big else WIN_BITS
    names = SLAVES_BIG if big else SLAVES
    slot = (adr >> 24) & 0xF          # adr[31:28] is 1 by construction: the core only
    off = adr & 0xFFFFFF              # forwards its IO window, and soc_bus ignores it
    if slot >= len(names):
        return 'default', 'empty_slot'
    if off >> wb[slot]:
        return 'default', 'hole'
    pos = ''
    if off >> 2 == 0:
        pos = 'first'
    elif off >> 2 == (1 << (wb[slot] - 2)) - 1:
        pos = 'last'
    return names[slot], pos


def sample_bus(c, adr, we, prev, big=False):
    """One bus request: decode bins and the back-to-back pair with prev (or None).
    big: the BIG map, whose bins are bus_big:*"""
    tgt, pos = bus_target(adr, big)
    if big:
        slot = (adr >> 24) & 0xF
        c.hit(f'bus_big:{tgt}:{"w" if we else "r"}')
        if pos == 'hole':
            c.hit(f'bus_big:{SLAVES_BIG[slot]}:hole')
        elif pos in ('first', 'last'):
            c.hit(f'bus_big:{tgt}:{pos}')
        return tgt
    slot = (adr >> 24) & 0xF
    c.hit(f'bus:{tgt}:{"w" if we else "r"}')
    if pos == 'empty_slot':
        c.hit(f'bus:empty_slot:{slot:x}')
    elif pos == 'hole':
        c.hit(f'bus:{SLAVES[slot]}:hole')
    elif pos:
        c.hit(f'bus:{tgt}:{pos}')
    if prev is not None:
        c.hit(f'bus:b2b:{prev}:{tgt}')
    return tgt


def accel_errors(H, W, C, KH, KW, Cout, in_buf, out_buf, raw, w_base, b_base):
    """Every reason accel_engine's CHECK state rejects a descriptor (spec 6.2 plus
    the extras in the README). Field widths are applied the way the CSRs truncate."""
    H, W, C = H & 0xFF, W & 0xFF, C & 0x1FF
    KH, KW, Cout = KH & 0xF, KW & 0xF, Cout & 0xFF
    w_base, b_base = w_base & 0x3FF, b_base & 0x3F
    why = []
    if KH == 0: why.append('kh0')
    if KW == 0: why.append('kw0')
    if C == 0: why.append('c0')
    if Cout == 0: why.append('cout0')
    if KH > H: why.append('kh_gt_h')
    if KW > W: why.append('kw_gt_w')
    # the engine computes these in fixed widths; mirror them
    ho, wo = (H - KH + 1) & 0xFF, (W - KW + 1) & 0xFF
    n_nt = ((Cout + 7) >> 3) & 0x3F
    k_len = (C * ((KH * KW) & 0xFF)) & 0x1FFFF
    in_bytes = (C * ((H * W) & 0xFFFF)) & 0xFFFFFF
    howo = (ho * wo) & 0xFFFF
    out_bytes = (howo * Cout) & 0xFFFFFF
    w_end = (w_base + k_len * n_nt) & 0x7FFFFF
    b_end = (b_base + (n_nt << 3)) & 0x3FF
    if in_bytes > 8192: why.append('in_big')
    if w_end > 1024: why.append('w_end')
    if b_end > 64: why.append('b_end')
    if not raw:
        if in_buf == out_buf: why.append('same_buf')
        if out_bytes > 8192: why.append('out_big')
    else:
        if howo != 1: why.append('raw_not_1x1')
        if Cout > 16: why.append('raw_cout_gt16')
    return why
