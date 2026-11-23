/*
 *  scope_ascom.h
 *  PHD Guiding
 *
 *  Created by Craig Stark.
 *  Copyright (c) 2006-2010 Craig Stark.
 *  All rights reserved.
 *
 *  Modified by Bret McKee
 *  Copyright (c) 2012-2013 Bret McKee
 *  All rights reserved.
 *
 *  This source code is distributed under the following "BSD" license
 *  Redistribution and use in source and binary forms, with or without
 *  modification, are permitted provided that the following conditions are met:
 *    Redistributions of source code must retain the above copyright notice,
 *     this list of conditions and the following disclaimer.
 *    Redistributions in binary form must reproduce the above copyright notice,
 *     this list of conditions and the following disclaimer in the
 *     documentation and/or other materials provided with the distribution.
 *    Neither the name of Bret McKee, Dad Dog Development,
 *     Craig Stark, Stark Labs nor the names of its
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

#ifndef SCOPE_ASCOM_INCLUDED
#define SCOPE_ASCOM_INCLUDED

#ifdef GUIDE_ASCOM

# include "comdispatch.h"

# include <atomic>
# include <condition_variable>
# include <mutex>
# include <thread>

class ScopeASCOM : public Scope
{
    GITEntry m_gitEntry;

    // DISPIDs we reuse
    DISPID dispid_connected;
    DISPID dispid_ispulseguiding;
    DISPID dispid_isslewing;
    DISPID dispid_pulseguide;
    DISPID dispid_declination;
    DISPID dispid_rightascension;
    DISPID dispid_siderealtime;
    DISPID dispid_sitelatitude;
    DISPID dispid_sitelongitude;
    DISPID dispid_siteelevation;
    DISPID dispid_slewtocoordinates;
    DISPID dispid_slewtocoordinates_async;
    DISPID dispid_raguiderate;
    DISPID dispid_decguiderate;
    DISPID dispid_sideofpier;
    DISPID dispid_destinationsideofpier;
    DISPID dispid_abortslew;
    DISPID dispid_tracking;
    DISPID dispid_trackingrate;

    // other private variables
    bool m_canCheckPulseGuiding;
    bool m_canGetCoordinates;
    bool m_canCheckResponding;
    bool m_canGetGuideRates;
    bool m_canSlew;
    bool m_canSlewAsync;
    bool m_canAbortSlew;
    bool m_canPulseGuide;
    bool m_canPark;
    bool m_canUnpark;
    bool m_canSetDeclinationRate;
    bool m_canSetRightAscensionRate;
    bool m_canMoveAxis[2];
    bool m_canSync;
    bool m_canSetPierSide;

    bool m_abortSlewWhenGuidingStuck;
    bool m_checkForSyncPulseGuide;

    std::thread m_respondingThread;
    std::mutex m_respondingThreadLock;
    std::condition_variable m_respondingThreadWake;
    bool m_respondingThreadStop;

    std::thread m_pierSideThread;
    std::atomic<bool> m_pierSideBusy;

    wxString m_choice; // name of chosen scope

    // private functions
    bool Create(DispatchObj& obj);
    bool IsGuiding(DispatchObj *pScopeDriver);
    bool IsSlewing(DispatchObj *pScopeDriver);
    bool AbortSlew(DispatchObj *pScopeDriver);
    void StartRespondingThread();
    void StopRespondingThread();
    void RespondingThreadLoop();
    void PierSideThreadMain(PierSide side);
    void JoinPierSideThread();

public:
    ScopeASCOM(const wxString& choice);
    virtual ~ScopeASCOM();
    static wxArrayString EnumAscomScopes();

    bool Connect() override;
    bool Disconnect() override;

    bool HasSetupDialog() const override;
    void SetupDialog() override;
    wxString DriverId() const override; // ASCOM ProgID of the chosen driver

    bool HasNonGuiMove() override;

    MOVE_RESULT Guide(GUIDE_DIRECTION direction, int durationMs) override;

    double GetDeclinationRadians() override;
    void EnumerateTrackingRates() override;
    bool GetTracking(bool *tracking, bool verbose) override;
    bool SetTracking(bool tracking) override;
    bool CanCheckTracking() override;
    bool CanSetTracking() override;
    bool GetTrackingRate(enum DriveRates *rate, bool verbose) override;
    bool GetTrackingRate(enum DriveRates *rate, double *ra_rate, double *dec_rate, bool verbose) override;
    bool SetTrackingRate(enum DriveRates rate, wxString *errMsg = nullptr) override;
    bool SetTrackingRateOffsets(double raRateOffset, double decRateOffset, wxString *errMsg = nullptr) override;
    bool GetGuideRates(double *pRAGuideRate, double *pDecGuideRate) override;
    bool GetCoordinates(double *ra, double *dec, double *siderealTime) override;
    bool CanCheckResponding() override;
    bool CheckResponding(wxString *error, unsigned int *code) override;
    bool GetMountAltAz(double *alt, double *az) override;
    bool GetSiteLatLong(double *latitude, double *longitude) override;
    bool GetSiteElevation(double *elevation) override;
    bool SetSiteLatLong(double latitude, double longitude) override;
    bool SetSiteElevation(double elevation) override;
    bool CanSlew() override;
    bool CanSlewAsync() override;
    bool CanReportPosition() override;
    bool CanPulseGuide() override;
    bool CanPark() override { return m_canPark; }
    bool CanUnpark() override { return m_canUnpark; }
    bool CanCheckSlewing() override;
    bool CanSetDeclinationRate() override;
    bool CanSetRightAscensionRate() override;
    bool CanMoveAxis(GuideAxis axis) override;
    bool ASCOM_MoveAxis(GuideAxis axis, double rate, wxString *errMsg = nullptr) override;
    bool GetAxisRates(GuideAxis axis, std::vector<AxisRate> *rates) override;
    bool CanSync() override;
    bool Park() override;
    bool Unpark() override;
    bool SlewToCoordinates(double ra, double dec) override;
    bool SlewToCoordinatesAsync(double ra, double dec) override;
    bool SyncToCoordinates(double ra, double dec, wxString *errMsg = nullptr) override;
    bool AbortSlew() override;
    bool Slewing() override;
    bool IsParked(bool *parked) override;
    bool GetEquatorialSystem(int *system) override;
    bool DoesRefraction(bool *refraction) override;
    PierSide SideOfPier() override;
    PierSide DestinationSideOfPier(double ra, double dec) override;
    bool CanSetSideOfPier() override;
    bool SetSideOfPier(PierSide side, wxString *errMsg = nullptr) override;
};

#endif // GUIDE_ASCOM
#endif // SCOPE_ASCOM_INCLUDED
