/*
 *  calibration_parity.h
 *  PHD Guiding
 *
 *  The guide parities of a calibration, from the mount's reported coordinates
 *
 *  This source code is distributed under the following "BSD" license
 *  Redistribution and use in source and binary forms, with or without
 *  modification, are permitted provided that the following conditions are met:
 *    Redistributions of source code must retain the above copyright notice,
 *     this list of conditions and the following disclaimer.
 *    Redistributions in binary form must reproduce the above copyright notice,
 *     this list of conditions and the following disclaimer in the
 *     documentation and/or other materials provided with the distribution.
 *    Neither the name of Craig Stark, Stark Labs nor the names of its
 *     contributors may be used to endorse or promote products derived from
 *     this software without specific prior written permission.
 *
 *  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 *  AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 *  IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 *  ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
 *  LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 *  CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
 *  SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
 *  INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
 *  CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
 *  ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 *  POSSIBILITY OF SUCH DAMAGE.
 *
 */

#ifndef CALIBRATION_PARITY_H_INCLUDED
#define CALIBRATION_PARITY_H_INCLUDED

#include <cmath>
#include <cstring>

// Parities are +1 (even), -1 (odd) and 0 (unknown), as in GuideParity.

// Stored in profiles: append only
enum ParityReason
{
    PARITY_NOT_MEASURED = 0, // Dec guiding is off
    PARITY_NO_COORDINATES = 1, // the mount's coordinates could not be read
    PARITY_SMALL_CHANGE = 2, // the reported value hardly changed on the leg out
    PARITY_NO_RETURN = 3, // it hardly changed on the return leg
    PARITY_SAME_DIRECTION = 4, // it went on in the same direction on the return leg
    PARITY_BELOW_FLOOR = 5, // out and back, but too little against the star's move
    PARITY_PULSES_SEEN = 6, // the report shows the pulses; the only reason with a known parity
};

// The names are part of the server API.
inline const char *ParityReasonName(ParityReason reason)
{
    switch (reason)
    {
    case PARITY_NO_COORDINATES:
        return "no_coordinates";
    case PARITY_SMALL_CHANGE:
        return "small_change";
    case PARITY_NO_RETURN:
        return "no_return";
    case PARITY_SAME_DIRECTION:
        return "same_direction";
    case PARITY_BELOW_FLOOR:
        return "below_floor";
    case PARITY_PULSES_SEEN:
        return "pulses_seen";
    default:
        return "not_measured";
    }
}

struct ParityRecord
{
    bool decided; // the rest up to starBack is set; false for a calibration made before these were kept
    int parity;
    ParityReason reason;
    double reportedOut; // arcsec on the sky, by the mount's coordinates; NAN when they could not be read
    double reportedBack;
    double starOut; // arcsec; NAN when the image scale is not known
    double starBack;
    bool fromClient; // a client has replaced the parity in force

    ParityRecord()
        : decided(false), parity(0), reason(PARITY_NOT_MEASURED), reportedOut(NAN), reportedBack(NAN), starOut(NAN),
          starBack(NAN), fromClient(false)
    {
    }
};

// The names are part of the server API.
inline const char *ParitySourceName(int parityInForce, bool fromClient)
{
    return parityInForce == 0 ? "none" : fromClient ? "client" : "measured";
}

// A difference of two RA values in hours, within 12 h either way
inline double WrapRADifference(double hours)
{
    return std::remainder(hours, 24.0);
}

// starArcsec is the star's move over both legs, 0 when the image scale is not known
inline ParityReason CheckReportedMove(double outArcsec, double backArcsec, double starArcsec)
{
    double const MIN_CHANGE = 1.0; // arcsec
    double const MIN_FRACTION = 0.25;

    if (std::isnan(outArcsec) || std::isnan(backArcsec))
        return PARITY_NO_COORDINATES;
    if (std::fabs(outArcsec) <= MIN_CHANGE)
        return PARITY_SMALL_CHANGE;
    if (std::fabs(backArcsec) <= MIN_CHANGE)
        return PARITY_NO_RETURN;
    if ((outArcsec > 0.0) == (backArcsec > 0.0))
        return PARITY_SAME_DIRECTION;
    if (std::fabs(outArcsec) + std::fabs(backArcsec) < MIN_FRACTION * starArcsec)
        return PARITY_BELOW_FLOOR;
    return PARITY_PULSES_SEEN;
}

// start, turn, end: RA in hours or Dec in degrees, NAN when not known; arcsecPerPixel: 0 when not known
inline ParityRecord DecideParity(bool isRA, double start, double turn, double end, double decDegrees, double outPx,
                                 double backPx, double arcsecPerPixel)
{
    ParityRecord r;
    r.decided = true;
    if (isRA)
    {
        double const arcsecPerHour = 15.0 * 3600.0 * std::cos(decDegrees * 3.14159265358979323846 / 180.0);
        r.reportedOut = WrapRADifference(turn - start) * arcsecPerHour;
        r.reportedBack = WrapRADifference(end - turn) * arcsecPerHour;
    }
    else
    {
        r.reportedOut = (turn - start) * 3600.0;
        r.reportedBack = (end - turn) * 3600.0;
    }
    if (arcsecPerPixel > 0.0)
    {
        r.starOut = outPx * arcsecPerPixel;
        r.starBack = backPx * arcsecPerPixel;
    }

    r.reason = CheckReportedMove(r.reportedOut, r.reportedBack, arcsecPerPixel > 0.0 ? r.starOut + r.starBack : 0.0);

    // true westward motion decreases RA, real northward motion increases Dec
    if (r.reason == PARITY_PULSES_SEEN)
        r.parity = (r.reportedOut > 0.0) == isRA ? -1 : 1;
    return r;
}

inline int ParseParity(const char *s)
{
    return std::strcmp(s, "+") == 0 ? 1 : std::strcmp(s, "-") == 0 ? -1 : 0;
}

// Returns the error text, or a null pointer when the request is good
inline const char *CheckParityRequest(const char *ra, const char *dec, const char *side, bool connected, bool calibrated,
                                      const char *calibrationSide, bool *badParams)
{
    *badParams = true;
    if ((!ra && !dec) || (ra && ParseParity(ra) == 0) || (dec && ParseParity(dec) == 0))
        return "expected ra and/or dec param \"+\" or \"-\"";
    if (!side || (std::strcmp(side, "east") != 0 && std::strcmp(side, "west") != 0 && std::strcmp(side, "?") != 0))
        return "expected pier_side param \"east\", \"west\" or \"?\"";

    *badParams = false;
    if (!connected)
        return "mount not connected";
    if (!calibrated) // also the case while the mount is calibrating
        return "mount not calibrated";
    if (std::strcmp(side, calibrationSide) != 0)
        return "calibration is for a different side of pier";
    return nullptr;
}

#endif
