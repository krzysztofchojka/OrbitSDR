#pragma once
// =====================================================================
//  GPS L1 C/A full-signal generator with a real navigation message.
//
//  A receiver that locks this signal reads the ephemeris out of the 50 bps
//  navigation data and solves a POSITION FIX at the location you type - the
//  generator is self-sufficient (no external tool, no RINEX file): it builds
//  a self-consistent synthetic 24-satellite constellation, so the broadcast
//  ephemeris and the transmitted code phases/Dopplers agree.
//
//  The GPS navigation-message machinery here (satellite position `satpos`,
//  pseudorange `computeRange`, subframe packing `eph2sbf`, the word parity
//  `computeChecksum`/`countBits`, the frame builder `generateNavMsg`, the C/A
//  `codegen`, and the WGS84 / GPS-time helpers) is ported from gps-sdr-sim:
//
//      https://github.com/osqzss/gps-sdr-sim
//      Copyright (c) 2015-2020 Takuji Ebinuma
//      Licensed under the MIT License (see the repository for the full text).
//
//  Adapted for OrbitSDR: a synthetic constellation instead of a RINEX read,
//  real-time sample generation instead of a file, floating-point carrier.
//
//  Baseband only; the carrier (L1 = 1575.42 MHz) is the transmitter's
//  Frequency. Transmit ONLY inside a shielded chamber / Faraday cage.
// =====================================================================

#include <array>
#include <cmath>
#include <complex>
#include <cstring>
#include <sstream>
#include <string>
#include <vector>
#include <algorithm>

namespace gpsnav {

// ---- constants (from gps-sdr-sim gpssim.h) ----
constexpr int   CA_SEQ_LEN = 1023;
constexpr int   N_SBF = 5;                 // subframes per frame
constexpr int   N_DWRD_SBF = 10;           // words per subframe
constexpr int   N_DWRD = (N_SBF + 1) * N_DWRD_SBF;   // 60-word buffer (prev subframe 5 + this frame)
constexpr double SECONDS_IN_WEEK = 604800.0;
constexpr double SECONDS_IN_HALF_WEEK = 302400.0;
constexpr double GM_EARTH = 3.986005e14;
constexpr double OMEGA_EARTH = 7.2921151467e-5;
constexpr double GPS_PI = 3.1415926535898;             // the value gps-sdr-sim scales with
constexpr double WGS84_RADIUS = 6378137.0;
constexpr double WGS84_ECCENTRICITY = 0.0818191908426;
constexpr double SPEED_OF_LIGHT = 2.99792458e8;
constexpr double LAMBDA_L1 = 0.190293672798365;
constexpr double CODE_FREQ = 1.023e6;
constexpr double CARR_TO_CODE = 1.0 / 1540.0;
constexpr double R2D = 57.2957795131;
constexpr double POW2_M5 = 0.03125, POW2_M19 = 1.907348632812500e-6, POW2_M29 = 1.862645149230957e-9;
constexpr double POW2_M31 = 4.656612873077393e-10, POW2_M33 = 1.164153218269348e-10;
constexpr double POW2_M43 = 1.136868377216160e-13, POW2_M55 = 2.775557561562891e-17;

struct gpstime_t { int week; double sec; };
struct ephem_t {
    int vflg;
    gpstime_t toc, toe;
    int iodc, iode;
    double deltan, cuc, cus, cic, cis, crc, crs, ecc, sqrta;
    double m0, omg0, inc0, aop, omgdot, idot, af0, af1, af2, tgd;
    int svhlth, codeL2;
    double n, sq1e2, A, omgkdot;   // derived
};
struct range_t { gpstime_t g; double range, rate, d, azel[2]; };

// ---- vector / geodesy helpers (ported) ----
inline void subVect(double* y, const double* a, const double* b) { y[0]=a[0]-b[0]; y[1]=a[1]-b[1]; y[2]=a[2]-b[2]; }
inline double normVect(const double* x) { return std::sqrt(x[0]*x[0]+x[1]*x[1]+x[2]*x[2]); }
inline double dotProd(const double* a, const double* b) { return a[0]*b[0]+a[1]*b[1]+a[2]*b[2]; }

inline void xyz2llh(const double* xyz, double* llh) {
    const double a = WGS84_RADIUS, e = WGS84_ECCENTRICITY, eps = 1.0e-3, e2 = e*e;
    if (normVect(xyz) < eps) { llh[0]=0; llh[1]=0; llh[2]=-a; return; }
    const double x=xyz[0], y=xyz[1], z=xyz[2];
    const double rho2 = x*x+y*y; double dz = e2*z;
    double zdz, nh, slat, n, dz_new;
    for (;;) {
        zdz = z + dz; nh = std::sqrt(rho2 + zdz*zdz); slat = zdz/nh;
        n = a/std::sqrt(1.0 - e2*slat*slat); dz_new = n*e2*slat;
        if (std::fabs(dz - dz_new) < eps) break;
        dz = dz_new;
    }
    llh[0] = std::atan2(zdz, std::sqrt(rho2)); llh[1] = std::atan2(y, x); llh[2] = nh - n;
}
inline void llh2xyz(const double* llh, double* xyz) {
    const double a = WGS84_RADIUS, e = WGS84_ECCENTRICITY, e2 = e*e;
    const double clat=std::cos(llh[0]), slat=std::sin(llh[0]), clon=std::cos(llh[1]), slon=std::sin(llh[1]);
    const double d = e*slat, n = a/std::sqrt(1.0 - d*d), nph = n + llh[2], tmp = nph*clat;
    xyz[0] = tmp*clon; xyz[1] = tmp*slon; xyz[2] = ((1.0 - e2)*n + llh[2])*slat;
}
inline void ltcmat(const double* llh, double t[3][3]) {
    const double slat=std::sin(llh[0]), clat=std::cos(llh[0]), slon=std::sin(llh[1]), clon=std::cos(llh[1]);
    t[0][0]=-slat*clon; t[0][1]=-slat*slon; t[0][2]=clat;
    t[1][0]=-slon;      t[1][1]=clon;       t[1][2]=0.0;
    t[2][0]=clat*clon;  t[2][1]=clat*slon;  t[2][2]=slat;
}
inline void ecef2neu(const double* xyz, double t[3][3], double* neu) {
    neu[0]=t[0][0]*xyz[0]+t[0][1]*xyz[1]+t[0][2]*xyz[2];
    neu[1]=t[1][0]*xyz[0]+t[1][1]*xyz[1]+t[1][2]*xyz[2];
    neu[2]=t[2][0]*xyz[0]+t[2][1]*xyz[1]+t[2][2]*xyz[2];
}
inline void neu2azel(double* azel, const double* neu) {
    azel[0] = std::atan2(neu[1], neu[0]); if (azel[0] < 0.0) azel[0] += 2.0*GPS_PI;
    const double ne = std::sqrt(neu[0]*neu[0] + neu[1]*neu[1]);
    azel[1] = std::atan2(neu[2], ne);
}

inline double subGpsTime(gpstime_t g1, gpstime_t g0) { return (g1.sec - g0.sec) + (double)(g1.week - g0.week) * SECONDS_IN_WEEK; }
inline gpstime_t incGpsTime(gpstime_t g0, double dt) {
    gpstime_t g1{g0.week, g0.sec + dt};
    g1.sec = std::round(g1.sec * 1000.0) / 1000.0;
    while (g1.sec >= SECONDS_IN_WEEK) { g1.sec -= SECONDS_IN_WEEK; g1.week++; }
    while (g1.sec < 0.0) { g1.sec += SECONDS_IN_WEEK; g1.week--; }
    return g1;
}

// ---- satellite position / velocity / clock (ported satpos) ----
inline void satpos(const ephem_t& eph, gpstime_t g, double* pos, double* vel, double* clk) {
    double tk = g.sec - eph.toe.sec;
    if (tk > SECONDS_IN_HALF_WEEK) tk -= SECONDS_IN_WEEK; else if (tk < -SECONDS_IN_HALF_WEEK) tk += SECONDS_IN_WEEK;
    const double mk = eph.m0 + eph.n*tk;
    double ek = mk, ekold = ek + 1.0, OneMinusecosE = 0.0;
    while (std::fabs(ek - ekold) > 1.0e-14) { ekold = ek; OneMinusecosE = 1.0 - eph.ecc*std::cos(ekold); ek = ek + (mk - ekold + eph.ecc*std::sin(ekold))/OneMinusecosE; }
    const double sek = std::sin(ek), cek = std::cos(ek);
    const double ekdot = eph.n/OneMinusecosE;
    const double pk = std::atan2(eph.sq1e2*sek, cek - eph.ecc) + eph.aop;
    const double pkdot = eph.sq1e2*ekdot/OneMinusecosE;
    const double s2pk = std::sin(2.0*pk), c2pk = std::cos(2.0*pk);
    const double uk = pk + eph.cus*s2pk + eph.cuc*c2pk;
    const double suk = std::sin(uk), cuk = std::cos(uk);
    const double ukdot = pkdot*(1.0 + 2.0*(eph.cus*c2pk - eph.cuc*s2pk));
    const double rk = eph.A*OneMinusecosE + eph.crc*c2pk + eph.crs*s2pk;
    const double rkdot = eph.A*eph.ecc*sek*ekdot + 2.0*pkdot*(eph.crs*c2pk - eph.crc*s2pk);
    const double ik = eph.inc0 + eph.idot*tk + eph.cic*c2pk + eph.cis*s2pk;
    const double sik = std::sin(ik), cik = std::cos(ik);
    const double ikdot = eph.idot + 2.0*pkdot*(eph.cis*c2pk - eph.cic*s2pk);
    const double xpk = rk*cuk, ypk = rk*suk;
    const double xpkdot = rkdot*cuk - ypk*ukdot, ypkdot = rkdot*suk + xpk*ukdot;
    const double ok = eph.omg0 + tk*eph.omgkdot - OMEGA_EARTH*eph.toe.sec;
    const double sok = std::sin(ok), cok = std::cos(ok);
    pos[0] = xpk*cok - ypk*cik*sok;
    pos[1] = xpk*sok + ypk*cik*cok;
    pos[2] = ypk*sik;
    const double tmp = ypkdot*cik - ypk*sik*ikdot;
    vel[0] = -eph.omgkdot*pos[1] + xpkdot*cok - tmp*sok;
    vel[1] = eph.omgkdot*pos[0] + xpkdot*sok + tmp*cok;
    vel[2] = ypk*cik*ikdot + ypkdot*sik;
    double tk2 = g.sec - eph.toc.sec;
    if (tk2 > SECONDS_IN_HALF_WEEK) tk2 -= SECONDS_IN_WEEK; else if (tk2 < -SECONDS_IN_HALF_WEEK) tk2 += SECONDS_IN_WEEK;
    const double relativistic = -4.442807633e-10*eph.ecc*eph.sqrta*sek;
    clk[0] = eph.af0 + tk2*(eph.af1 + tk2*eph.af2) + relativistic - eph.tgd;
    clk[1] = eph.af1 + 2.0*tk2*eph.af2;
}

// ---- pseudorange / range rate (ported computeRange, no ionosphere) ----
inline void computeRange(range_t* rho, const ephem_t& eph, gpstime_t g, const double xyz[3]) {
    double pos[3], vel[3], clk[2], los[3];
    satpos(eph, g, pos, vel, clk);
    subVect(los, pos, xyz);
    const double tau = normVect(los)/SPEED_OF_LIGHT;
    pos[0] -= vel[0]*tau; pos[1] -= vel[1]*tau; pos[2] -= vel[2]*tau;
    const double xrot = pos[0] + pos[1]*OMEGA_EARTH*tau, yrot = pos[1] - pos[0]*OMEGA_EARTH*tau;
    pos[0] = xrot; pos[1] = yrot;
    subVect(los, pos, xyz);
    const double range = normVect(los);
    rho->d = range;
    rho->range = range - SPEED_OF_LIGHT*clk[0];
    rho->rate = dotProd(vel, los)/range;
    rho->g = g;
    double llh[3], neu[3], tmat[3][3];
    xyz2llh(xyz, llh); ltcmat(llh, tmat); ecef2neu(los, tmat, neu); neu2azel(rho->azel, neu);
}

inline int checkSatVisibility(const ephem_t& eph, gpstime_t g, const double* xyz, double elvMaskDeg, double* azel) {
    if (eph.vflg != 1) return -1;
    double llh[3], neu[3], pos[3], vel[3], clk[2], los[3], tmat[3][3];
    xyz2llh(xyz, llh); ltcmat(llh, tmat);
    satpos(eph, g, pos, vel, clk);
    subVect(los, pos, xyz); ecef2neu(los, tmat, neu); neu2azel(azel, neu);
    return (azel[1]*R2D > elvMaskDeg) ? 1 : 0;
}

// ---- C/A code (ported codegen; ca in {0,1}) ----
inline void codegen(int* ca, int prn) {
    static const int delay[] = {5,6,7,8,17,18,139,140,141,251,252,254,255,256,257,258,
                                469,470,471,472,473,474,509,512,513,514,515,516,859,860,861,862};
    if (prn < 1 || prn > 32) return;
    int g1[CA_SEQ_LEN], g2[CA_SEQ_LEN], r1[10], r2[10], c1, c2;
    for (int i = 0; i < 10; i++) r1[i] = r2[i] = -1;
    for (int i = 0; i < CA_SEQ_LEN; i++) {
        g1[i] = r1[9]; g2[i] = r2[9];
        c1 = r1[2]*r1[9];
        c2 = r2[1]*r2[2]*r2[5]*r2[7]*r2[8]*r2[9];
        for (int j = 9; j > 0; j--) { r1[j] = r1[j-1]; r2[j] = r2[j-1]; }
        r1[0] = c1; r2[0] = c2;
    }
    for (int i = 0, j = CA_SEQ_LEN - delay[prn-1]; i < CA_SEQ_LEN; i++, j++)
        ca[i] = (1 - g1[i]*g2[j % CA_SEQ_LEN]) / 2;
}

// ---- subframes from ephemeris (ported eph2sbf, no ionosphere/UTC) ----
inline void eph2sbf(const ephem_t& eph, unsigned long sbf[5][N_DWRD_SBF]) {
    const unsigned long ura = 0UL, dataId = 1UL, sbf4_page25_svId = 63UL, sbf5_page25_svId = 51UL;
    unsigned long wn = 0UL;
    unsigned long toe = (unsigned long)(eph.toe.sec/16.0);
    unsigned long toc = (unsigned long)(eph.toc.sec/16.0);
    unsigned long iode = (unsigned long)eph.iode;
    unsigned long iodc = (unsigned long)eph.iodc;
    long deltan = (long)(eph.deltan/POW2_M43/GPS_PI);
    long cuc = (long)(eph.cuc/POW2_M29), cus = (long)(eph.cus/POW2_M29);
    long cic = (long)(eph.cic/POW2_M29), cis = (long)(eph.cis/POW2_M29);
    long crc = (long)(eph.crc/POW2_M5),  crs = (long)(eph.crs/POW2_M5);
    unsigned long ecc = (unsigned long)(eph.ecc/POW2_M33);
    unsigned long sqrta = (unsigned long)(eph.sqrta/POW2_M19);
    long m0 = (long)(eph.m0/POW2_M31/GPS_PI), omg0 = (long)(eph.omg0/POW2_M31/GPS_PI);
    long inc0 = (long)(eph.inc0/POW2_M31/GPS_PI), aop = (long)(eph.aop/POW2_M31/GPS_PI);
    long omgdot = (long)(eph.omgdot/POW2_M43/GPS_PI), idot = (long)(eph.idot/POW2_M43/GPS_PI);
    long af0 = (long)(eph.af0/POW2_M31), af1 = (long)(eph.af1/POW2_M43), af2 = (long)(eph.af2/POW2_M55);
    long tgd = (long)(eph.tgd/POW2_M31);
    unsigned long svhlth = (unsigned long)eph.svhlth, codeL2 = (unsigned long)eph.codeL2;
    unsigned long wna = (unsigned long)(eph.toe.week % 256);
    unsigned long toa = (unsigned long)(eph.toe.sec/4096.0);

    // Subframe 1
    sbf[0][0] = 0x8B0000UL<<6; sbf[0][1] = 0x1UL<<8;
    sbf[0][2] = ((wn&0x3FFUL)<<20) | ((codeL2&0x3UL)<<18) | ((ura&0xFUL)<<14) | ((svhlth&0x3FUL)<<8) | (((iodc>>8)&0x3UL)<<6);
    sbf[0][3] = 0UL; sbf[0][4] = 0UL; sbf[0][5] = 0UL;
    sbf[0][6] = (tgd&0xFFUL)<<6;
    sbf[0][7] = ((iodc&0xFFUL)<<22) | ((toc&0xFFFFUL)<<6);
    sbf[0][8] = ((af2&0xFFUL)<<22) | ((af1&0xFFFFUL)<<6);
    sbf[0][9] = (af0&0x3FFFFFUL)<<8;
    // Subframe 2
    sbf[1][0] = 0x8B0000UL<<6; sbf[1][1] = 0x2UL<<8;
    sbf[1][2] = ((iode&0xFFUL)<<22) | ((crs&0xFFFFUL)<<6);
    sbf[1][3] = ((deltan&0xFFFFUL)<<14) | (((m0>>24)&0xFFUL)<<6);
    sbf[1][4] = (m0&0xFFFFFFUL)<<6;
    sbf[1][5] = ((cuc&0xFFFFUL)<<14) | (((ecc>>24)&0xFFUL)<<6);
    sbf[1][6] = (ecc&0xFFFFFFUL)<<6;
    sbf[1][7] = ((cus&0xFFFFUL)<<14) | (((sqrta>>24)&0xFFUL)<<6);
    sbf[1][8] = (sqrta&0xFFFFFFUL)<<6;
    sbf[1][9] = (toe&0xFFFFUL)<<14;
    // Subframe 3
    sbf[2][0] = 0x8B0000UL<<6; sbf[2][1] = 0x3UL<<8;
    sbf[2][2] = ((cic&0xFFFFUL)<<14) | (((omg0>>24)&0xFFUL)<<6);
    sbf[2][3] = (omg0&0xFFFFFFUL)<<6;
    sbf[2][4] = ((cis&0xFFFFUL)<<14) | (((inc0>>24)&0xFFUL)<<6);
    sbf[2][5] = (inc0&0xFFFFFFUL)<<6;
    sbf[2][6] = ((crc&0xFFFFUL)<<14) | (((aop>>24)&0xFFUL)<<6);
    sbf[2][7] = (aop&0xFFFFFFUL)<<6;
    sbf[2][8] = (omgdot&0xFFFFFFUL)<<6;
    sbf[2][9] = ((iode&0xFFUL)<<22) | ((idot&0x3FFFUL)<<8);
    // Subframe 4, page 25
    sbf[3][0] = 0x8B0000UL<<6; sbf[3][1] = 0x4UL<<8;
    sbf[3][2] = (dataId<<28) | (sbf4_page25_svId<<22);
    sbf[3][3]=0UL; sbf[3][4]=0UL; sbf[3][5]=0UL; sbf[3][6]=0UL; sbf[3][7]=0UL; sbf[3][8]=0UL; sbf[3][9]=0UL;
    // Subframe 5, page 25
    sbf[4][0] = 0x8B0000UL<<6; sbf[4][1] = 0x5UL<<8;
    sbf[4][2] = (dataId<<28) | (sbf5_page25_svId<<22) | ((toa&0xFFUL)<<14) | ((wna&0xFFUL)<<6);
    sbf[4][3]=0UL; sbf[4][4]=0UL; sbf[4][5]=0UL; sbf[4][6]=0UL; sbf[4][7]=0UL; sbf[4][8]=0UL; sbf[4][9]=0UL;
}

// ---- parity (ported countBits / computeChecksum) ----
inline unsigned long countBits(unsigned long v) {
    const int S[] = {1,2,4,8,16};
    const unsigned long B[] = {0x55555555UL,0x33333333UL,0x0F0F0F0FUL,0x00FF00FFUL,0x0000FFFFUL};
    unsigned long c = v;
    c = ((c>>S[0])&B[0]) + (c&B[0]);
    c = ((c>>S[1])&B[1]) + (c&B[1]);
    c = ((c>>S[2])&B[2]) + (c&B[2]);
    c = ((c>>S[3])&B[3]) + (c&B[3]);
    c = ((c>>S[4])&B[4]) + (c&B[4]);
    return c;
}
inline unsigned long computeChecksum(unsigned long source, int nib) {
    const unsigned long bmask[6] = {0x3B1F3480UL,0x1D8F9A40UL,0x2EC7CD00UL,0x1763E680UL,0x2BB1F340UL,0x0B7A89C0UL};
    unsigned long d = source & 0x3FFFFFC0UL;
    const unsigned long D29 = (source>>31)&0x1UL, D30 = (source>>30)&0x1UL;
    if (nib) {
        if ((D30 + countBits(bmask[4] & d)) % 2) d ^= (0x1UL<<6);
        if ((D29 + countBits(bmask[5] & d)) % 2) d ^= (0x1UL<<7);
    }
    unsigned long D = d;
    if (D30) D ^= 0x3FFFFFC0UL;
    D |= ((D29 + countBits(bmask[0] & d)) % 2) << 5;
    D |= ((D30 + countBits(bmask[1] & d)) % 2) << 4;
    D |= ((D29 + countBits(bmask[2] & d)) % 2) << 3;
    D |= ((D30 + countBits(bmask[3] & d)) % 2) << 2;
    D |= ((D30 + countBits(bmask[4] & d)) % 2) << 1;
    D |= ((D29 + countBits(bmask[5] & d)) % 2);
    D &= 0x3FFFFFFFUL;
    return D;
}

// ---- one satellite channel ----
struct Channel {
    int prn = 0;
    int ca[CA_SEQ_LEN];
    double f_carr = 0, f_code = 0;
    double code_phase = 0;
    gpstime_t g0{0, 0};
    unsigned long sbf[5][N_DWRD_SBF];
    unsigned long dwrd[N_DWRD];
    int iword = 0, ibit = 0, icode = 0;
    int codeCA = 1, dataBit = 1;
    range_t rho0{};
    std::complex<double> carr{1, 0}, cstep{1, 0};
    double azel[2]{0, 0};
};

// ---- nav-message frame builder (ported generateNavMsg) ----
inline void generateNavMsg(gpstime_t g, Channel& chan, int init) {
    gpstime_t g0;
    g0.week = g.week;
    g0.sec = (double)(((unsigned long)(g.sec + 0.5)) / 30UL) * 30.0;   // align to the 30 s frame
    chan.g0 = g0;
    const unsigned long wn = (unsigned long)(g0.week % 1024);
    unsigned long tow = ((unsigned long)g0.sec) / 6UL;
    unsigned long prevwrd = 0UL;
    if (init == 1) {
        for (int iwrd = 0; iwrd < N_DWRD_SBF; iwrd++) {
            unsigned sbfwrd = chan.sbf[4][iwrd];
            if (iwrd == 1) sbfwrd |= ((tow & 0x1FFFFUL) << 13);
            sbfwrd |= (prevwrd << 30) & 0xC0000000UL;
            const int nib = ((iwrd == 1) || (iwrd == 9)) ? 1 : 0;
            chan.dwrd[iwrd] = computeChecksum(sbfwrd, nib);
            prevwrd = chan.dwrd[iwrd];
        }
    } else {
        for (int iwrd = 0; iwrd < N_DWRD_SBF; iwrd++) { chan.dwrd[iwrd] = chan.dwrd[N_DWRD_SBF*N_SBF + iwrd]; prevwrd = chan.dwrd[iwrd]; }
    }
    for (int isbf = 0; isbf < N_SBF; isbf++) {
        tow++;
        for (int iwrd = 0; iwrd < N_DWRD_SBF; iwrd++) {
            unsigned sbfwrd = chan.sbf[isbf][iwrd];
            if (isbf == 0 && iwrd == 2) sbfwrd |= (wn & 0x3FFUL) << 20;
            if (iwrd == 1) sbfwrd |= ((tow & 0x1FFFFUL) << 13);
            sbfwrd |= (prevwrd << 30) & 0xC0000000UL;
            const int nib = ((iwrd == 1) || (iwrd == 9)) ? 1 : 0;
            chan.dwrd[(isbf+1)*N_DWRD_SBF + iwrd] = computeChecksum(sbfwrd, nib);
            prevwrd = chan.dwrd[(isbf+1)*N_DWRD_SBF + iwrd];
        }
    }
}

// ---- code phase / data-bit counters for a channel (ported computeCodePhase) ----
inline void computeCodePhase(Channel& chan, range_t rho1, double dt) {
    const double rhorate = (rho1.range - chan.rho0.range) / dt;
    chan.f_carr = -rhorate / LAMBDA_L1;
    chan.f_code = CODE_FREQ + chan.f_carr * CARR_TO_CODE;
    double ms = ((subGpsTime(chan.rho0.g, chan.g0) + 6.0) - chan.rho0.range / SPEED_OF_LIGHT) * 1000.0;
    int ims = (int)ms;
    chan.code_phase = (ms - (double)ims) * CA_SEQ_LEN;
    chan.iword = ims / 600; ims -= chan.iword * 600;
    chan.ibit = ims / 20;   ims -= chan.ibit * 20;
    chan.icode = ims;
    if (chan.iword < 0) chan.iword = 0; if (chan.iword >= N_DWRD) chan.iword = N_DWRD - 1;
    chan.codeCA = chan.ca[(int)chan.code_phase] * 2 - 1;
    chan.dataBit = (int)((chan.dwrd[chan.iword] >> (29 - chan.ibit)) & 0x1UL) * 2 - 1;
    chan.rho0 = rho1;
}

// wrap an angle into [-pi, pi) - the range the broadcast semicircle fields can hold
inline double wrapPi(double a) {
    a = std::fmod(a, 2.0 * GPS_PI);
    if (a >= GPS_PI) a -= 2.0 * GPS_PI;
    if (a < -GPS_PI) a += 2.0 * GPS_PI;
    return a;
}

// ---- build a self-consistent synthetic 24-SV constellation ----
inline void buildConstellation(std::array<ephem_t, 33>& eph, int week, double toeSec) {
    for (int prn = 1; prn <= 32; prn++) {
        ephem_t e{};
        e.vflg = (prn <= 24) ? 1 : 0;              // a nominal 24-satellite constellation
        e.toe = {week, toeSec}; e.toc = {week, toeSec};
        e.iode = 1; e.iodc = 1;
        const int plane = (prn - 1) % 6, slot = (prn - 1) / 6;
        e.sqrta = std::sqrt(26560000.0);
        e.ecc = 0.003;
        e.inc0 = wrapPi(55.0 * GPS_PI / 180.0);
        e.omg0 = wrapPi(plane * (GPS_PI / 3.0));               // RAAN per plane (60 deg)
        e.m0 = wrapPi(slot * (GPS_PI / 2.0) + plane * 0.3);    // mean anomaly spread
        e.aop = 0.0;
        e.deltan = 0.0; e.idot = 0.0; e.omgdot = 0.0;
        e.cuc = e.cus = e.cic = e.cis = e.crc = e.crs = 0.0;
        e.af0 = e.af1 = e.af2 = e.tgd = 0.0;
        e.svhlth = 0; e.codeL2 = 1;
        e.A = e.sqrta * e.sqrta;
        e.n = std::sqrt(GM_EARTH/(e.A*e.A*e.A)) + e.deltan;
        e.sq1e2 = std::sqrt(1.0 - e.ecc*e.ecc);
        e.omgkdot = e.omgdot - OMEGA_EARTH;
        eph[(size_t)prn] = e;
    }
}

}  // namespace gpsnav
