/*
 *  planetary.h
 *  PHD Guiding
 *
 *  Solar, lunar and planetary detection extensions by Leo Shatz
 *  Copyright (c) 2023-2026 Leo Shatz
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

#pragma once

#include <opencv2/opencv.hpp>
#include <opencv2/highgui.hpp>
#include <opencv2/imgproc.hpp>

#include "ser_file.h"

#include <memory>

class Scope;

// Solar, lunar and planetary detection state and control class
class SolarSystemObject
{
private:
    // Solar system object guiding parameters
    bool m_paramEnabled;
    bool m_paramDetectionPaused;
    bool m_paramSurfaceTracking;
    bool m_paramRoiEnabled;

    double m_paramMinRadius;
    double m_paramMaxRadius;
    int m_paramLowThreshold;
    int m_paramHighThreshold;
    bool m_paramShowElementsButtonState;
    bool m_paramNoiseFilterState;
    int m_paramProfileId;

    bool m_requestPlanetaryModeUpdate;
    bool m_showVisualElements;
    bool m_prevCaptureActive;
    bool m_measuringSharpnessMode;
    bool m_unknownHFD;
    double m_focusSharpness;
    int m_starProfileSize;

    float m_eccentricity;
    float m_angle;

    int m_cachedScaledWidth;
    int m_cachedScaledHeight;
    wxImage *m_cachedTrackerImage;
    wxBitmap m_cachedTrackerScaledBitmap;

    wxImage m_lockTargetImageOk;
    int m_lockTargetWidthOk;
    int m_lockTargetHeightOk;
    wxImage m_lockTargetImageBad;
    int m_lockTargetWidthBad;
    int m_lockTargetHeightBad;

    wxMutex m_syncLock;

    int m_peak;
    double m_snr;
    double m_mass;
    double m_noiseStdDev;
    double m_detectionTime;
    bool m_remoteData;

    std::atomic<bool> m_updateDiameters;
    std::atomic<bool> m_disableCustomRateOverride;

    struct RateRequest
    {
        int id;
        bool report;
        wxString rate;
        double raOffset;
        double decOffset;
        int failures;
        bool pausing;
        const char *heldBy;
        wxStopWatch age;
    };
    class RateRequestTimer : public wxTimer
    {
        SolarSystemObject *m_owner;

    public:
        RateRequestTimer(SolarSystemObject *owner) : m_owner(owner) { }
        void Notify() override { m_owner->SendRequestedTrackingRateFirst(); }
    };
    std::unique_ptr<RateRequest> m_rateRequest;
    RateRequestTimer m_rateRequestTimer;
    bool m_sendingRateRequest;
    bool m_rateRequestRefused;
    int m_lastRateRequestId;

    const char *TrackingRateHeldBy() const;
    int PutRateRequest(const wxString& rate, double ra_offset, double dec_offset, bool report);
    void ReportRateRequest(const RateRequest& request, const char *result) const;
    bool SendRateToMount(const wxString& rate, double ra_offset, double dec_offset);
    void DeliverRateRequest();

    std::vector<cv::Point2f> m_diskContour;
    int m_centoid_x;
    int m_centoid_y;
    int m_sm_circle_x;
    int m_sm_circle_y;
    int m_frameWidth;
    int m_frameHeight;

    // Surface tracking state
    int m_detectedFeatures;
    struct SurfaceDetectionState
    {
        double variance;
        double trackingQuality;
    } m_surf;

    // SER file currently used for logging image frames
    bool m_videoLogEnabled;
    SERFile *m_SER;

public:
    // Solar system object detection modes
    enum DetectionMode
    {
        DETECTION_MODE_DISK = 1,
        DETECTION_MODE_SURFACE = 2
    };

    wxString m_statusMsg;
    bool m_detected;
    float m_center_x;
    float m_center_y;
    int m_radius;
    int m_searchRegion;
    float m_prevSearchRegion;

    bool m_roiActive;
    cv::Rect m_roiRect;
    bool m_userLClick;
    int m_clicked_x;
    int m_clicked_y;

    double m_planetaryFittingScore;
    int m_planetaryContourPoints;
    int m_detectionCounter;

    // PHD2 parameters saved before enabling solar system object mode and restored after disabling
    bool m_phd2_MassChangeThresholdEnabled;
    bool m_phd2_UseSubframes;
    bool m_phd2_MultistarEnabled;

    // Used for watching changes in the tracking state and rate
    bool m_prevMountTracking;
    wxString m_prevTrackingRate;

public:
    SolarSystemObject();
    ~SolarSystemObject();

    void LoadProfileSettings();
    void SaveProfileSettings();

    bool FindSolarSystemObject(const usImage *pImage, bool autoSelect = false);

    PHD_Point GetScaledTracker(wxBitmap& scaledBitmap, const PHD_Point& star, double scale);

    DetectionMode GetPlanetDetectMode() const
    {
        if (m_paramSurfaceTracking)
            return DETECTION_MODE_SURFACE;
        else
            return DETECTION_MODE_DISK;
    }

    double GetHFD();
    wxString GetHfdLabel();
    bool IsPixelMetrics();
    void ZoomStarProfile(int rotation);
    void ToggleSharpness();
    void GetDetectionStatus(wxString& statusMsg);
    void GetPlanetMetrics(double& snr, double& mass, double& hfd, unsigned short& peak);
    void NotifyCameraConnect(bool connected);
    void OnLClick(usImage *pImage, double& x, double& y);
    bool UpdateCaptureState(bool CaptureActive);
    bool Get_SolarSystemObjMode();
    void Set_SolarSystemObjMode(bool enabled);
    void Set_SurfaceDetectionMode(bool enabled);

    bool GetDetectionPausedState() { return m_paramDetectionPaused; }
    void SetDetectionPausedState(bool paused) { m_paramDetectionPaused = paused; }
    bool GetSurfaceTrackingState() { return m_paramSurfaceTracking; }
    void SetSurfaceTrackingState(bool enabled)
    {
        m_paramSurfaceTracking = enabled;
        m_measuringSharpnessMode = enabled;
        m_unknownHFD = true;
    }

    bool GetPlanetaryModeUpdate() { return m_requestPlanetaryModeUpdate; }
    void SetPlanetaryModeUpdate(bool state) { m_requestPlanetaryModeUpdate = state; }

    bool GetMinMaxDiametersUpdate() { return m_updateDiameters.exchange(false); }
    void SetMinMaxDiametersUpdate() { m_updateDiameters = true; }
    bool GetDisableCustomRateOverride() { return m_disableCustomRateOverride.exchange(false); }
    void SetDisableCustomRateOverride() { m_disableCustomRateOverride = true; }

    void Set_minRadius(double val) { m_paramMinRadius = val; }
    double Get_minRadius() { return m_paramMinRadius; }
    void Set_maxRadius(double val) { m_paramMaxRadius = val; }
    double Get_maxRadius() { return m_paramMaxRadius; }
    bool GetRoiEnableState() { return m_paramRoiEnabled; }
    void SetRoiEnableState(bool enabled) { m_paramRoiEnabled = enabled; }
    void Set_lowThreshold(int value) { m_paramLowThreshold = value; }
    int Get_lowThreshold() { return m_paramLowThreshold; }
    void Set_highThreshold(int value) { m_paramHighThreshold = value; }
    int Get_highThreshold() { return m_paramHighThreshold; }
    bool SetLimits(int minRadius, int maxRadius);
    bool SetLimitsPersisted(int minRadius, int maxRadius);

    struct RemoteDetection
    {
        uint32_t frame = 0;
        bool valid = false;
        bool detected = false;
        float x = 0;
        float y = 0;
        int radius = 0;
        int minRadius = 0;
        int maxRadius = 0;
        int peak = 0;
        int features = 0;
        double mass = 0;
        double snr = 0;
        double sharpness = 0;
        double quality = 0;
        double dispersion = 0;
        int roiX = 0;
        int roiY = 0;
        int roiW = 0;
        int roiH = 0;
    };
    void SetRemoteDetectionResult(const RemoteDetection& result);
    void WaitRemoteDetection(uint32_t frame);

    struct PlanetHandoverState
    {
        bool planetaryMode = false;
        bool detected = false;
        double cx = 0;
        double cy = 0;
        int radius = 0;
        int minRadius = 0;
        int maxRadius = 0;
        int cannyHigh = 0;
    };
    void GetPlanetHandoverState(PlanetHandoverState& state);
    void SetDetectionThresholds(int high, int low);

    bool GetMountTrackingState(bool& trackingValid, bool& tracking, wxString& rate, bool& offsetsValid, double& raOffset,
                               double& decOffset);
    bool SetMountTrackingRate(const wxString& rate, double ra_rate, double dec_rate);

    // id: 0 when the mount has the rate, else the number of its MountTrackingRate event
    bool RequestMountTrackingRate(const wxString& rate, double ra_rate, double dec_rate, bool report, int *id);
    void SendRequestedTrackingRate();
    void SendRequestedTrackingRateFirst();
    void FlushRequestedTrackingRate(Scope *scope);
    void DropRequestedTrackingRate(const char *reason);

    void ShowVisualElements(bool state);
    bool VisualElementsEnabled() { return m_showVisualElements; }
    void SetShowFeaturesButtonState(bool state) { m_paramShowElementsButtonState = state; }
    bool GetShowFeaturesButtonState() { return m_paramShowElementsButtonState; }
#ifdef DEVELOPER_MODE
    void SetNoiseFilterState(bool enable) { m_paramNoiseFilterState = enable; }
    bool GetNoiseFilterState() { return m_paramNoiseFilterState; }
#endif
    void SetVideoLogging(bool enable);
    bool GetVideoLogging() { return m_videoLogEnabled; }
    void CloseVideoLog();

public:
    // Displaying visual aid for solar system object parameter tuning
    bool m_showMinMaxDiameters;
    wxStopWatch m_DiameterStopWatch;
    void RefreshMinMaxDiameters()
    {
        m_DiameterStopWatch.Start();
        m_showMinMaxDiameters = true;
    }
    void VisualHelper(wxDC& dc, Star primaryStar, double scaleFactor);

public:
    bool GetCalSettings(double *dec, double *speed);
    void SetTimeLapse(int msec);

private:
    wxStopWatch m_SolarSystemObjWatchdog;
    typedef struct
    {
        float x;
        float y;
        float radius;
    } CircleDescriptor;
    struct LineParameters
    {
        bool valid;
        bool vertical;
        float slope;
        float b;
    } m_DiameterLineParameters;
    typedef struct WeightedCircle
    {
        float x;
        float y;
        float r;
        float score;
    } WeightedCircle;

private:
    Star::FindMode m_StarFindMode_Saved;

private:
    void SaveVideoFrame(const cv::Mat& src, int bppFactor);
    void CalcPlanetMetrics(const cv::Mat& image, int centerX, int centerY, int r, int annulusWidth, double& mass,
                           double& snr, int& peak);
    double CalcSharpness(const cv::Mat& src, int filtMin, int filtMax);
    void CalcLineParams(CircleDescriptor p1, CircleDescriptor p2);
    int RefineDiskCenter(float& bestScore, CircleDescriptor& diskCenter, std::vector<cv::Point2f>& diskContour, int minRadius,
                         int maxRadius, float searchRadius, float resolution = 1.0);
    float FindContourCenter(CircleDescriptor& diskCenter, CircleDescriptor& smallestCircle,
                            std::vector<cv::Point2f>& bestContourVector, cv::Moments& mu, int minRadius, int maxRadius);
    void FindCenters(const cv::Mat& image, const std::vector<cv::Point>& contour, CircleDescriptor& bestCentroid,
                     CircleDescriptor& smallestCircle, std::vector<cv::Point2f>& bestContour, cv::Moments& mu, int minRadius,
                     int maxRadius);
    bool FindOrbisCenter(const cv::Mat& src, int minRadius, int maxRadius, bool roiActive, cv::Point2f& clickedPoint,
                         cv::Rect& roiRect, bool activeRoiLimits, float distanceRoiMax);
    bool GetSurfaceFeatures();
    void CheckMountTrackingState();
    bool ConsumeRemoteDetection(cv::Rect& roiRect, bool& roiActive);

    RemoteDetection m_remoteDetection;
    wxMutex m_remoteDetMutex;
    wxCondition m_remoteDetCond;
};

// Queued message details
struct SolarPlanetaryMessage
{
    enum PLANETARY_MESSAGE_TYPE
    {
        PLANETARY_MODE_CHANGE = 1,
    } type;
    bool enabled;
};
