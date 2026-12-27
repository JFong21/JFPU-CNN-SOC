// The GPS receiver's registers (slot 8, gps/rtl/gps_core.sv has the same map)
#pragma once
#include "soc.h"

#define GPS_BASE        0x18000000u
#define GPS_ID          REG(GPS_BASE + 0x000)
#define GPS_CTRL        REG(GPS_BASE + 0x004)     // [0] run: take samples
#define GPS_STATUS      REG(GPS_BASE + 0x008)
#define   GPS_ST_ACQ     0x01u                    // acquisition engine busy
#define   GPS_ST_CAP     0x02u                    // snapshot being captured
#define   GPS_ST_MEAS    0x04u                    // a measurement latch waits
#define   GPS_ST_REC     0x08u                    // navigation records wait
#define   GPS_ST_WAIT    0x20u                    // the source can wait (simulation file)
#define   GPS_ST_LATE    0x40u                    // a channel start came too late
#define GPS_COUNT_LO    REG(GPS_BASE + 0x00C)
#define GPS_COUNT_HI    REG(GPS_BASE + 0x010)
#define GPS_MEAS_PERIOD REG(GPS_BASE + 0x014)
#define GPS_MEAS_NEXT   REG(GPS_BASE + 0x018)
#define GPS_MEAS_ACK    REG(GPS_BASE + 0x01C)
#define GPS_MEAS_N_LO   REG(GPS_BASE + 0x020)
#define GPS_MEAS_N_HI   REG(GPS_BASE + 0x024)
#define GPS_IFW         REG(GPS_BASE + 0x028)
#define GPS_PULLMS      REG(GPS_BASE + 0x02C)
#define GPS_SYNCTH      REG(GPS_BASE + 0x030)
#define GPS_FCODE0R     REG(GPS_BASE + 0x034)
#define GPS_KAR         REG(GPS_BASE + 0x038)
#define GPS_BITEN       REG(GPS_BASE + 0x03C)   // [0] bit loop after bit sync
#define GPS_GAIN(i)     REG(GPS_BASE + 0x040 + 4 * (i))
#define GPS_NAV_HI      REG(GPS_BASE + 0x080)
#define GPS_NAV_LO      REG(GPS_BASE + 0x084)     // reading pops the record
#define GPS_NAV_COUNT   REG(GPS_BASE + 0x088)
#define GPS_ACQ_PRN     REG(GPS_BASE + 0x090)
#define GPS_ACQ_K       REG(GPS_BASE + 0x094)
#define GPS_ACQ_FSTART  REG(GPS_BASE + 0x098)
#define GPS_ACQ_FSTEP   REG(GPS_BASE + 0x09C)
#define GPS_ACQ_NBINS   REG(GPS_BASE + 0x0A0)
#define GPS_ACQ_DSTART  REG(GPS_BASE + 0x0A4)
#define GPS_ACQ_NBLK    REG(GPS_BASE + 0x0A8)
#define GPS_ACQ_CMD     REG(GPS_BASE + 0x0AC)     // 1 capture, 2 search
#define GPS_ACQ_PEAK    REG(GPS_BASE + 0x0B0)
#define GPS_ACQ_PD      REG(GPS_BASE + 0x0B4)
#define GPS_ACQ_PB      REG(GPS_BASE + 0x0B8)
#define GPS_ACQ_SUM_LO  REG(GPS_BASE + 0x0BC)
#define GPS_ACQ_SUM_HI  REG(GPS_BASE + 0x0C0)
#define GPS_SNAP_N      REG(GPS_BASE + 0x0C4)
#define GPS_ST_PRN      REG(GPS_BASE + 0x0D0)
#define GPS_ST_C        REG(GPS_BASE + 0x0D4)
#define GPS_ST_F        REG(GPS_BASE + 0x0D8)
#define GPS_ST_FCW      REG(GPS_BASE + 0x0DC)
#define GPS_ST_FCODE    REG(GPS_BASE + 0x0E0)
#define GPS_ST_AT       REG(GPS_BASE + 0x0E4)
#define GPS_CH_CMD      REG(GPS_BASE + 0x0E8)     // [3:0] channel, [8] start, [9] stop
#define GPS_STALLS      REG(GPS_BASE + 0x0F0)
#define GPS_SRC0        REG(GPS_BASE + 0x0F4)     // UDP: {datagrams lost, datagrams}
#define GPS_SRC1        REG(GPS_BASE + 0x0F8)     // UDP: sequence errors
#define GPS_CH_STATE(k) REG(GPS_BASE + 0x100 + 16 * (k))
#define GPS_CH_MEAS0(k) REG(GPS_BASE + 0x104 + 16 * (k))   // {active, chip[25:16], frac[15:0]}
#define GPS_CH_MEAS1(k) REG(GPS_BASE + 0x108 + 16 * (k))   // epoch count
#define GPS_CH_FCW(k)   REG(GPS_BASE + 0x10C + 16 * (k))
#define GPS_NCH 12
