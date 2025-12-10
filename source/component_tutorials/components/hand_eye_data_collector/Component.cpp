/**
 * This file is part of ArmarX.
 *
 * ArmarX is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation.
 *
 * ArmarX is distributed in the hope that it will be useful, but
 * WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program. If not, see <http://www.gnu.org/licenses/>.
 *
 * @package    component_tutorials::ArmarXObjects::hand_eye_data_collector
 * @author     ol1584_islam ( ol1584_islam at partner dot kit dot edu )
 * @date       2025
 * @copyright  http://www.gnu.org/licenses/gpl-2.0.txt
 *             GNU General Public License
 */


#include "Component.h"

// Include headers you only need in function definitions in the .cpp.

#include <ArmarXCore/core/logging/Logging.h>
#include <filesystem>
#include <nlohmann/json_fwd.hpp>
#include <unordered_set>
#include <SimoxUtility/json.h>
// #include <SimoxUtility/math/pose/pose.h>
// #include <SimoxUtility/math/pose/invert.h>
#include <VirtualRobot/XML/RobotIO.h>
#include <VirtualRobot/MathTools.h>
#include <ArmarXCore/core/time/CycleUtil.h>
#include <RobotAPI/libraries/core/FramedPose.h>

#include <nlohmann/json.hpp>

#include <ArmarXCore/libraries/DecoupledSingleComponent/Decoupled.h>


namespace component_tutorials::components::hand_eye_data_collector
{

    const std::string
    Component::defaultName = "hand_eye_data_collector";

    
    armarx::PropertyDefinitionsPtr
    Component::createPropertyDefinitions()
    {
        armarx::PropertyDefinitionsPtr defs = new armarx::ComponentPropertyDefinitions(getConfigIdentifier());

        defs->component(localizer); // cmp.localizer = component name for ArMarkerLocalizer

        defs->optional(
            robotFile,
            "robot.File", 
            "Robot file (VirtualRobot) describing the scene nodes.");

        defs->optional(
            baseNodeName, 
            "robot.BaseNode",
            "Base node name (B).");

        defs->optional(
            neckNodeName,
            "robot.NeckNode", 
            "Neck (or tool/EE) node name (N).");

        defs->optional(
            rgbNodename, 
            "robot.RGBNode",
            "Kinect RGB node name.");

        defs->optional(
            calibrationNodeName, 
            "robot.CalibrationNode",
            "Kinect Calibration node name");

        defs->optional(localizerMarkerID, 
                        "loc.MarkerID",
                "Marker ID to use (-1 = any).");

        defs->optional(
            outputJsonPath,
            "output.JsonPath", 
            "Path to write the hand–eye dataset JSON and read from for the solver .");

        defs->optional(
            extrinsic_tranform_json_,
            "p.handeye.JsonOutputPath",
            "Optional path to write solved X (as JSON)."
        );

        defs->optional(
            burstSampleCount,
            "burst.SampleCount", 
            "Samples per Add.");

        defs->optional(
            burstSleepMillis,
            "burst.SleepMillis", 
            "Sleep per sample.");

        defs->optional(
            burstMaxMillis,
            "burst.MaxMillis", 
            "Max time per Add.");

        defs->optional(gate_max_rot_deg_,
                "gate.MaxRotDeg",
         "Rotation gating threshold in degrees for burst outlier rejection.");

        defs->optional( gate_max_trans_mm_,
                           "gate.MaxTrans", 
                    "Translation gating threshold (same units as your poses, e.g., mm or m).");

        defs->optional(rot_factor,
                           "outlier.RotFactor", 
                    " Factor to find outlier based on median .");

        defs->optional(trans_factor,
                           "outlier.TransFactor", 
                    " Factor to find outlier based on median .");


        return defs;
    }


    void
    Component::onInitComponent()
    {
        // Load robot model
        std::string resolved = armarx::ArmarXDataPath::resolvePath(robotFile);
        ARMARX_INFO << "Component PID=" << getpid();
        ARMARX_INFO << "Loading robot from: " << resolved;
        robot = VirtualRobot::RobotIO::loadRobot(
        resolved, VirtualRobot::RobotIO::RobotDescription::eStructure);
    }


    void
    Component::onConnectComponent()
    {
        
        
        createRemoteGuiTab();
        RemoteGui_startRunningTask();
        
        if (task)
        {
            task->stop();
            task->join();
            task = nullptr;
        }
        task = new armarx::SimpleRunningTask<>([this]() { this->run(); });
        task->start();

    }


    void
    Component::onDisconnectComponent()
    {
        task->stop();
        localizer = nullptr;

    }


    void
    Component::onExitComponent()
    {
    }


    std::string
    Component::getDefaultName() const
    {
        return Component::defaultName;
    }


    std::string
    Component::GetDefaultName()
    {
        return Component::defaultName;
    }



    void Component::run()
    {
        armarx::CycleUtil cycle(50);

       

        while (!task->isStopped()) 
        {   

            if (!localizer) {
                break; // Localizer disconnected. Wait for reconnect.
            }
            visionx::ArMarkerLocalizationResultList localizationResults;
            try {
                localizationResults = localizer->GetLatestLocalizationResult();
            } catch (const Ice::Exception&) {
                 break; // Localizer disconnected. Wait for reconnect.
            }

            ARMARX_VERBOSE << "Got " << localizationResults.size() << " localization results.";

            std::optional<visionx::ArMarkerLocalizationResult> result;

            if (localizationResults.size() > 0)
            {
                if (localizerMarkerID < 0)
                {
                    result = localizationResults.front();
                }
                else
                {
                    for (const auto& r : localizationResults)
                    {
                        if (r.id == localizerMarkerID)
                        {
                            result = r;
                            break;
                        }
                    }
                }
            }


            if (result) {
                ARMARX_VERBOSE << "Using marker with id " << result->id;
                armarx::FramedPosePtr framedPose = armarx::FramedPosePtr::dynamicCast(result->pose);

                const auto& dt = result->timestamp; // DateTime
                IceUtil::Time t = IceUtil::Time::microSeconds(static_cast<IceUtil::Int64>(dt.timeSinceEpoch.microSeconds));
                int64_t ts_us = t.toMicroSeconds();
                
                Eigen::Matrix4f ArmarkerInRGB = framedPose->toEigen();


                VirtualRobot::RobotNodePtr rgbNode = robot->getRobotNode(rgbNodename);
                VirtualRobot::RobotNodePtr calibrationNode = robot->getRobotNode(calibrationNodeName);

                
                armarx::FramedPose framedCameraPose( ArmarkerInRGB, rgbNode->getName(), robot->getName());
                framedCameraPose.changeFrame(robot, calibrationNode->getName());

                Eigen::Matrix4f ArmarkerInCalibrationDirect = framedCameraPose.toEigen();

                // Eigen::Matrix4f rgbInCalibraion = rgbInCalibrationFrame(robot, rgbNodename, calibrationNodeName);
                // Eigen::Matrix4f ArmarkerInCalibration = rgbInCalibraion*ArmarkerInRGB;

                // Eigen::Matrix4f diff = ArmarkerInCalibration - ArmarkerInCalibrationDirect;

                // onLocalizationResult(ArmarkerInCalibrationDirect);

                {
                    std::lock_guard<std::mutex> lk(mtx_);
                    markerTsLatestUs_ = ts_us;
                    markerInCameraLatest_ = ArmarkerInCalibrationDirect;
                }

                // --- Debugging only ---
                debug_timestamps_.push_back(ts_us);
                if (debug_timestamps_.size() > 20) {
                    debug_timestamps_.erase(debug_timestamps_.begin()); // keep only last 20
                }

            }

            cycle.waitForCycleDuration();

        }

    }


    // void Component::onLocalizationResult(const Eigen::Matrix4f& markerPoseInCamera)
    // {
    //     std::lock_guard<std::mutex> lk(mtx_);
    //     markerInCameraLatest_ = markerPoseInCamera; // T_C->M
    // }


    void Component::addSample() 
    {
        using namespace std::chrono;

        std::vector<Eigen::Matrix4f> A_samples; A_samples.reserve(burstSampleCount);
        std::vector<Eigen::Matrix4f> B_samples; B_samples.reserve(burstSampleCount);
        
        std::unordered_set<int64_t> seen_ts;   // de-dup by localizer time
        seen_ts.reserve(burstSampleCount * 2);

        int duplicate_count = 0;  
        
        const auto t_start = steady_clock::now();


        while ((int)A_samples.size() < burstSampleCount) 
        {
            // Timeout guard
            const auto elapsed = duration_cast<milliseconds>(steady_clock::now() - t_start).count();
            if (elapsed > burstMaxMillis) 
            {
                ARMARX_WARNING << "Burst capture timed out: "
                               << A_samples.size() << "/" << burstSampleCount << " samples collected.";
                break;
            }

            std::optional<Eigen::Matrix4f> marker_in_camera;
            std::optional<int64_t>         marker_ts_us;
            {
                std::lock_guard<std::mutex> lk(mtx_);
                marker_in_camera = markerInCameraLatest_;
                marker_ts_us     = markerTsLatestUs_;
            }
            if (!marker_in_camera || !marker_ts_us)
            {
                // ARMARX_WARNING << "No marker pose in camera available yet. Cannot add sample.";
                // return;
                std::this_thread::sleep_for(milliseconds(burstSleepMillis));
                continue;
            }


                // Skip if we already captured this exact localizer frame
            if (seen_ts.count(*marker_ts_us)) {
            ++duplicate_count;
            std::this_thread::sleep_for(milliseconds(burstSleepMillis));
            continue;
            }

            // Refresh robot clone to get up-to-date kinematics
            RobotState::synchronizeLocalClone(robot);

            // Compute current robot state
            Eigen::Matrix4f neck_in_base;
            try
            {
                neck_in_base = neckInBaseFrame(robot, baseNodeName, neckNodeName);
                
            } catch (const std::exception& e)
            {
                // ARMARX_WARNING << "Failed to compute base->neck transform: " << e.what();
                // return;

                ARMARX_WARNING << "neckInBaseFrame failed during burst: " << e.what();
                std::this_thread::sleep_for(milliseconds(burstSleepMillis));
                continue;
            }
            A_samples.push_back(*marker_in_camera);
            B_samples.push_back(neck_in_base);
            
            seen_ts.insert(*marker_ts_us);

            std::this_thread::sleep_for(milliseconds(burstSleepMillis));
        }

        if (duplicate_count > 0) {
            ARMARX_INFO << "Total duplicates skipped in this burst: " 
                        << duplicate_count;
        }

        if (A_samples.empty() || B_samples.empty())
        {
            ARMARX_WARNING << "No samples collected. Not adding.";
            return;
        }

        auto A_kept = (gate_max_rot_deg_ > 0.f && gate_max_trans_mm_ > 0.f)
              ? gate_se3_burst(A_samples, gate_max_rot_deg_, gate_max_trans_mm_, "A")
              : A_samples;

        auto B_kept = (gate_max_rot_deg_ > 0.f && gate_max_trans_mm_ > 0.f)
                      ? gate_se3_burst(B_samples, gate_max_rot_deg_, gate_max_trans_mm_, "B")
                      : B_samples;

        const Eigen::Matrix4f A_avg = averageTransformMarkley(A_kept);
        const Eigen::Matrix4f B_avg = averageTransformMarkley(B_kept);

        // Sample s;
        // s.timestamp = armarx::TimeUtil::GetTime();
        // s.A_marker_in_cam = *marker_in_camera;
        // s.B_neck_in_base  = neck_in_base;

        Sample s;
        s.timestamp        = armarx::TimeUtil::GetTime();
        s.A_marker_in_cam  = A_avg;
        s.B_neck_in_base   = B_avg;

        samples_.push_back(std::move(s));
        // ARMARX_IMPORTANT << "Added sample #" << samples_.size();
        ARMARX_IMPORTANT << "Added averaged sample with "
                     << A_kept.size() << " A-samples and "
                     << B_kept.size() << " B-samples.";

    }



    void Component::saveJson() 
    {   
        namespace fs = std::filesystem;
        fs::path outPath = armarx::ArmarXDataPath::resolvePath(outputJsonPath);
        fs::create_directories(outPath.parent_path());

        nlohmann::json j;
        j["meta"] = {
            {"component", getName()},
            {"robot_file", armarx::ArmarXDataPath::resolvePath(robotFile)},
            {"base_node", baseNodeName},
            {"neck_node", neckNodeName},
            {"count", samples_.size()}
        };

        auto& arr = j["samples"];
        arr = nlohmann::json::array();

        for (const auto& s : samples_) {
            nlohmann::json js;
            js["A_marker_in_cam"] = s.A_marker_in_cam;
            js["B_neck_in_base"]  = s.B_neck_in_base;
            js["timestamp_datetime"] = armarx::TimeUtil::toStringDateTime(s.timestamp);
            js["timestamp_seconds"]  = s.timestamp.toSeconds();
            arr.push_back(std::move(js));
        }

        ARMARX_IMPORTANT << "Writing hand–eye dataset to: " << outPath.string()
                        << "\n" << j.dump(2);
        nlohmann::write_json(outPath.string(), j, 2);
    }


    void Component::deleteLatestSample()
    {
        if (!samples_.empty())
        {
            samples_.pop_back();
            ARMARX_IMPORTANT << "Deleted latest sample.";
        }
        else
        {
            ARMARX_IMPORTANT << "No samples to delete.";
        }
    }


    void Component::clearSamples()
    {
        samples_.clear();
        ARMARX_IMPORTANT << "Cleared all samples.";
    }

    void Component::createRemoteGuiTab()
    {
        using namespace armarx::RemoteGui::Client;

        tab_.btnAdd.setLabel("Add sample (A,B)");
        tab_.btnDlt.setLabel("delete latest sample  (A,B)");
        tab_.btnSave.setLabel("Save dataset");
        tab_.btnClear.setLabel("Clear samples");
        tab_.btnCompute.setLabel("Compute Extrinsic Transform");
        tab_.lblInfo.setText("0 samples");

        VBoxLayout root{
            tab_.btnAdd,
            tab_.btnDlt,
            tab_.btnSave,
            tab_.btnClear,
            tab_.btnCompute,
            VSpacer(),
            tab_.lblInfo
        };
        RemoteGui_createTab(getName(), root, &tab_);
    }


    void Component::RemoteGui_update()
    {
        if (tab_.btnAdd.wasClicked())  addSample();
        if (tab_.btnDlt.wasClicked())  deleteLatestSample();
        if (tab_.btnSave.wasClicked()) saveJson();
        if (tab_.btnClear.wasClicked()) clearSamples();
        if (tab_.btnCompute.wasClicked()) {
            load_json(outputJsonPath);
            // load_json(outputJsonPath1);
            // load_json(outputJsonPath2);
            // load_json(outputJsonPath3);
            remove_small_motion_pairs(/*min_rot_deg=*/1.0, /*min_trans_mm=*/10.0);
            solve_AX_equals_XB();
            // refine_x_nonlin(/*max_iters=*/20, /*rot_w=*/1.0, /*trans_w=*/0.001);
            reject_outliers_by_residual(rot_factor, trans_factor);
            solve_AX_equals_XB();

            save_result();
        }

        tab_.lblInfo.setText(std::to_string(samples_.size()) + " samples");
    }
    



    Eigen::Matrix3f Component::averageRotationMarkley(const std::vector<Eigen::Matrix3f>& Rs)
    {
        if (Rs.empty()) return Eigen::Matrix3f::Identity();

        // Accumulate 4x4 matrix M = sum(q q^T) using unit quaternions
        Eigen::Matrix4f M = Eigen::Matrix4f::Zero();
        for (const auto& R : Rs) {
            Eigen::Quaternionf q(R);
            q.normalize();
            Eigen::Vector4f v(q.w(), q.x(), q.y(), q.z());
            M += v * v.transpose();
        }
        // Largest eigenvector of M is the mean quaternion
        Eigen::SelfAdjointEigenSolver<Eigen::Matrix4f> es(M);
        Eigen::Vector4f vmax = es.eigenvectors().col(3); // max eigenvalue
        Eigen::Quaternionf qmean(vmax(0), vmax(1), vmax(2), vmax(3));
        qmean.normalize();
        return qmean.toRotationMatrix();
    }

    Eigen::Matrix4f Component::averageTransformMarkley(const std::vector<Eigen::Matrix4f>& Ts)
    {
        if (Ts.empty()) return Eigen::Matrix4f::Identity();

        // Split R and t
        std::vector<Eigen::Matrix3f> Rs; Rs.reserve(Ts.size());
        Eigen::Vector3f t_sum = Eigen::Vector3f::Zero();

        for (const auto& T : Ts) {
            Rs.push_back(T.topLeftCorner<3,3>());
            t_sum += T.block<3,1>(0,3);
        }

        Eigen::Matrix3f R_avg = averageRotationMarkley(Rs);
        Eigen::Vector3f t_avg = t_sum / static_cast<float>(Ts.size());

        Eigen::Matrix4f T_avg = Eigen::Matrix4f::Identity();
        T_avg.topLeftCorner<3,3>() = R_avg;
        T_avg.block<3,1>(0,3)      = t_avg;
        return T_avg;
    }


    float Component::rot_angle_deg(const Eigen::Matrix3f& Rref, const Eigen::Matrix3f& R)
    {
        Eigen::Matrix3f D = Rref.transpose() * R;
        float c = 0.5f * (D.trace() - 1.0f);
        c = std::max(-1.0f, std::min(1.0f, c));
        return std::acos(c) * 180.0f / float(M_PI);
    }

        // One-pass outlier rejection for a set of SE(3) samples
    std::vector<Eigen::Matrix4f> Component::gate_se3_burst( const std::vector<Eigen::Matrix4f>& Ts,
                                                            float max_rot_deg ,
                                                            float max_trans_mm,
                                                            const std::string& tag )
    {
        const std::size_t original = Ts.size();

        if (Ts.empty()) 
        {
            ARMARX_WARNING << "gate_se3_burst[" << tag << "]: empty input.";
            return Ts;
        }

        // First mean (Markley for R, average for t)
        auto T_mean = averageTransformMarkley(Ts);

        std::vector<Eigen::Matrix4f> kept;
        kept.reserve(Ts.size());

        for (const auto& T : Ts) {
            float ang = rot_angle_deg(T_mean.topLeftCorner<3,3>(), T.topLeftCorner<3,3>());
            float dmm = (T.block<3,1>(0,3) - T_mean.block<3,1>(0,3)).norm(); // assume mm units
            if (ang <= max_rot_deg && dmm <= max_trans_mm)
                kept.push_back(T);
        }

        const std::size_t kept_n   = kept.size();
        const std::size_t rej_n    = (kept_n <= original ? original - kept_n : 0);
        const float kept_pct       = original ? (100.f * float(kept_n) / float(original)) : 0.f;

        if (kept.empty()) {
        ARMARX_WARNING << "gate_se3_burst[" << tag << "]: kept 0/" << original
                       << " (0%). Thresholds: rot <= " << max_rot_deg
                       << " deg, trans <= " << max_trans_mm << ". Returning original set (fail-safe).";
        return Ts; // fail-safe
        }

        ARMARX_INFO << "gate_se3_burst[" << tag << "]: kept " << kept_n << "/" << original
                << " (" << kept_pct << "%), rejected " << rej_n
                << ". Thresholds: rot <= " << max_rot_deg
                << " deg, trans <= " << max_trans_mm << ".";

        return kept;
        
    }

    std::array<std::array<float,4>,4>Component::toArray4x4(const Eigen::Matrix4f& T) {
        std::array<std::array<float,4>,4> a{};
        for (int r=0; r<4; ++r)
            for (int c=0; c<4; ++c)
                a[r][c] = T(r,c);
        return a;
    }   

    

    Eigen::Matrix4f Component::neckInBaseFrame(const VirtualRobot::RobotPtr& robot,
                                              const std::string& baseNodeName,
                                              const std::string& neckNodeName)
    {
        if (!robot) throw std::runtime_error("Robot not loaded.");

        auto base = robot->getRobotNode(baseNodeName);
        auto neck = robot->getRobotNode(neckNodeName);

        if (!base) throw std::runtime_error("Base node '" + baseNodeName + "' not found.");
        if (!neck) throw std::runtime_error("Neck node '" + neckNodeName + "' not found.");

        armarx::FramedPose neckInBase(Eigen::Matrix4f::Identity(), neck->getName(), robot->getName());
        neckInBase.changeFrame(robot, base->getName());

        return neckInBase.toEigen();
    }


    Eigen::Matrix4f Component::rgbInCalibrationFrame(const VirtualRobot::RobotPtr& robot,
                                               const std::string& rgbNodename,
                                               const std::string& calibrationNodeName)
    {
        if (!robot) throw std::runtime_error("Robot not loaded.");

        auto kinectRGB = robot->getRobotNode(rgbNodename);
        auto kinectCalibration = robot->getRobotNode(calibrationNodeName);

        if (!kinectRGB) throw std::runtime_error("RGB node '" + rgbNodename + "' not found.");
        if (!kinectCalibration) throw std::runtime_error("Calibraiton node '" + calibrationNodeName + "' not found.");

        armarx::FramedPose rgbInCalibration(Eigen::Matrix4f::Identity(), kinectRGB->getName(), robot->getName());
        rgbInCalibration.changeFrame(robot, kinectCalibration->getName());

        return rgbInCalibration.toEigen();


    }


 // the denitions for the solving the extrinsic transformations

    Eigen::Matrix4d Component::to_matrix4d(const std::vector<std::vector<double>>& m) const
    {
        if (m.size() != 4)
            throw std::runtime_error("Matrix must have 4 rows");
        for (size_t r = 0; r < m.size(); ++r) {
            if (m[r].size() != 4)
                throw std::runtime_error("Matrix must be 4x4");
        }

        Eigen::Matrix4d T;
        for (int r = 0; r < 4; ++r)
            for (int c = 0; c < 4; ++c)
                T(r, c) = m[r][c];

        // Extract R and make it a proper rotation
        Eigen::Matrix3d R = T.block<3,3>(0,0);

        if (!R.allFinite()) {
            throw std::runtime_error("Rotation contains NaN/Inf");
        }

        const Eigen::Matrix3d RtR = R.transpose() * R;
        const double ortho_err = (RtR - Eigen::Matrix3d::Identity()).norm();
        const double det_err   = std::abs(R.determinant() - 1.0);

        constexpr double WARN_TOL = 1e-6;  // project if above this
        constexpr double HARD_TOL = 1e-3;  // throw if above this

        if (ortho_err > HARD_TOL || det_err > HARD_TOL) {
            throw std::runtime_error("Rotation far from SO(3)");
        }

        if (ortho_err > WARN_TOL || det_err > WARN_TOL) {
            ARMARX_WARNING << "Rotation slightly off SO(3). "
                           << "ortho_err=" << ortho_err
                           << " det_err=" << det_err
                           << " -> projecting back to SO(3)";

            // Polar decomposition (nearest rotation)
            Eigen::JacobiSVD<Eigen::Matrix3d> svd(R, Eigen::ComputeFullU | Eigen::ComputeFullV);
            Eigen::Matrix3d U = svd.matrixU();
            Eigen::Matrix3d V = svd.matrixV();
            Eigen::Matrix3d Rproj = U * V.transpose();

            // Ensure det +1 (proper rotation)
            if (Rproj.determinant() < 0) {
                Eigen::Matrix3d S = Eigen::Matrix3d::Identity();
                S(2,2) = -1;
                Rproj = U * S * V.transpose();
            }

            T.block<3,3>(0,0) = Rproj;
        }

        return T;    
    }

    void Component::decompose(const Eigen::Matrix4d& T, Eigen::Matrix3d& R, Eigen::Vector3d& t)
    {
        R = T.block<3,3>(0,0);
        t = T.block<3,1>(0,3);
    }

    Eigen::Vector3d Component::so3_log(const Eigen::Matrix3d& R)
    {
        // Rotation matrix logarithm -> rotation vector (axis * angle)
        double cos_theta = (R.trace() - 1.0) * 0.5;
        cos_theta = std::max(-1.0, std::min(1.0, cos_theta));
        double theta = std::acos(cos_theta);

        // Very small angle: use first-order approximation
        if (theta < 1e-9) {
            return Eigen::Vector3d(
                (R(2,1) - R(1,2)) * 0.5,
                (R(0,2) - R(2,0)) * 0.5,
                (R(1,0) - R(0,1)) * 0.5
            );
        }

        // Near pi (180 deg): standard formula becomes unstable because sin(theta) ~ 0
        if (M_PI - theta < 1e-6) {
            // Robust axis extraction: pick the largest diagonal to avoid division by small numbers
            double rx = std::sqrt(std::max(0.0, (R(0,0) + 1.0) * 0.5));
            double ry = std::sqrt(std::max(0.0, (R(1,1) + 1.0) * 0.5));
            double rz = std::sqrt(std::max(0.0, (R(2,2) + 1.0) * 0.5));

            Eigen::Vector3d n; // rotation axis (unit)
            if (rx >= ry && rx >= rz && rx > 1e-12) {
                n << rx,
                     (R(0,1) + R(1,0)) / (4.0 * rx),
                     (R(0,2) + R(2,0)) / (4.0 * rx);
            } else if (ry >= rx && ry >= rz && ry > 1e-12) {
                n << (R(0,1) + R(1,0)) / (4.0 * ry),
                     ry,
                     (R(1,2) + R(2,1)) / (4.0 * ry);
            } else if (rz > 1e-12) {
                n << (R(0,2) + R(2,0)) / (4.0 * rz),
                     (R(1,2) + R(2,1)) / (4.0 * rz),
                     rz;
            } else {
                // Degenerate fallback: derive axis from skew-symmetric part
                n << R(2,1) - R(1,2), R(0,2) - R(2,0), R(1,0) - R(0,1);
            }
            if (n.norm() > 0) n.normalize();
            return M_PI * n; // omega = theta * axis, with theta ~= pi
        }

        // General case
        Eigen::Vector3d w;
        w << R(2,1) - R(1,2),
             R(0,2) - R(2,0),
             R(1,0) - R(0,1);
        w *= 0.5 * theta / std::sin(theta);
        return w;
    }

    // ---------- JSON loader ----------
    void Component::load_json(const std::string& json_path)
    {
        std::lock_guard<std::mutex> lk(mtx_);

        std::ifstream ifs(json_path);
        if (!ifs) {
            throw std::runtime_error("Cannot open JSON input: " + json_path);
        }
        nlohmann::json j; ifs >> j;

        // A_list_.clear();
        // B_list_.clear();

        // Accept two common layouts:
        // (1) { "calibration_data": { "samples": [ { "A_matrix": [[...]], "B_matrix": [[...]] }, ... ] } }
        // (2) { "A_matrices": [ [[...]], ... ], "B_matrices": [ [[...]], ... ] }
        if (j.contains("samples") && j["samples"].is_array()) 
        {
            const auto& samples = j["samples"];

            std::vector<Eigen::Matrix4d> A_abs, B_abs;
            A_abs.reserve(samples.size());
            B_abs.reserve(samples.size());

            // load absolute
            for (const auto& s : samples) {
                auto A = to_matrix4d(s.at("A_marker_in_cam").get<std::vector<std::vector<double>>>());
                auto B = to_matrix4d(s.at("B_neck_in_base").get<std::vector<std::vector<double>>>());
                A_abs.push_back(A);
                B_abs.push_back(B);
            }

            // // compute relatives
            // A_list_.clear();
            // B_list_.clear();
            for (size_t i = 1; i < A_abs.size(); ++i) {
                Eigen::Matrix4d A_rel = A_abs[i] * A_abs[i-1].inverse();
                Eigen::Matrix4d B_rel = B_abs[i].inverse() * B_abs[i-1];
                A_list_.push_back(A_rel);
                B_list_.push_back(B_rel);
            }

            // for (size_t i=0; i<A_list_.size(); ++i) {
            //     double a_rot_deg = so3_log(A_list_[i].block<3,3>(0,0)).norm() * 180.0/M_PI;
            //     double b_rot_deg = so3_log(B_list_[i].block<3,3>(0,0)).norm() * 180.0/M_PI;
            //     double a_t_mm = A_list_[i].block<3,1>(0,3).norm();
            //     double b_t_mm = B_list_[i].block<3,1>(0,3).norm();
                // ARMARX_INFO << "rel["<<i<<"] A: rot="<<a_rot_deg<<" deg, |t|="<<a_t_mm<<" mm  "
                            // << "B: rot="<<b_rot_deg<<" deg, |t|="<<b_t_mm<<" mm";
            // }

        }
        else {
            throw std::runtime_error("Unsupported JSON layout for hand-eye data");
        }

        if (A_list_.size() < 2)
            throw std::runtime_error("Not enough sample for relative motion pairs (need >= 2)");
    }


    void Component::remove_small_motion_pairs(double min_rot_deg,
                                          double min_trans_mm)
    {
        using std::vector;
        const size_t N = A_list_.size();

        vector<Eigen::Matrix4d> A_new, B_new;
        A_new.reserve(N);
        B_new.reserve(N);

        size_t removed = 0;

        for (size_t i = 0; i < N; ++i) {
            const auto &A = A_list_[i];
            const auto &B = B_list_[i];

            // rotation angles (deg)
            Eigen::AngleAxisd aaA(A.topLeftCorner<3,3>());
            Eigen::AngleAxisd aaB(B.topLeftCorner<3,3>());
            double rotA_deg = std::abs(aaA.angle()) * 180.0 / M_PI;
            double rotB_deg = std::abs(aaB.angle()) * 180.0 / M_PI;

            // translation magnitudes (mm)
            double tA_mm = A.topRightCorner<3,1>().norm();
            double tB_mm = B.topRightCorner<3,1>().norm();

            bool small_rot  = (rotA_deg < min_rot_deg) && (rotB_deg < min_rot_deg);
            bool small_trans= (tA_mm   < min_trans_mm) && (tB_mm   < min_trans_mm);

            // if BOTH rotation and translation are tiny in A and in B → skip
            if (small_rot && small_trans) {
                ARMARX_INFO << "[hand-eye] dropping pair " << i
                            << " due to too small motion: "
                            << "rotA=" << rotA_deg << " deg, tA=" << tA_mm
                            << " mm; rotB=" << rotB_deg << " deg, tB=" << tB_mm << " mm";
                ++removed;
                continue;
            }

            A_new.push_back(A);
            B_new.push_back(B);
        }

        A_list_.swap(A_new);
        B_list_.swap(B_new);

        ARMARX_INFO << "[hand-eye] removed " << removed
                    << " pairs with too-small motion; "
                    << A_list_.size() << " pairs remain";
    }


    // ---------- Solver: AX = XB ----------
    void Component::solve_AX_equals_XB()
    {
        std::lock_guard<std::mutex> lk(mtx_);

        // 1) Solve rotation R from: R_a_i * R = R * R_b_i
        //    Using Park–Martin: log(R_a_i) = R * log(R_b_i)
        //    => find R that best aligns {beta_i} to {alpha_i} via Wahba/SVD.
        std::vector<Eigen::Vector3d> alpha, beta;
        alpha.reserve(A_list_.size());
        beta.reserve(B_list_.size());

        for (size_t i = 0; i < A_list_.size(); ++i) {
            Eigen::Matrix3d R_a, R_b; Eigen::Vector3d t_a, t_b;
            decompose(A_list_[i], R_a, t_a);
            decompose(B_list_[i], R_b, t_b);
            alpha.push_back(so3_log(R_a));
            beta.push_back(so3_log(R_b));
        }

        // Build cross-covariance M = sum alpha_i * beta_i^T
        Eigen::Matrix3d M = Eigen::Matrix3d::Zero();
        for (size_t i = 0; i < alpha.size(); ++i)
            M += alpha[i] * beta[i].transpose();

        Eigen::JacobiSVD<Eigen::Matrix3d> svd(M, Eigen::ComputeFullU | Eigen::ComputeFullV);
        Eigen::Matrix3d U = svd.matrixU();
        Eigen::Matrix3d V = svd.matrixV();
        Eigen::Matrix3d R = U * V.transpose();
        if (R.determinant() < 0) {
            // enforce proper rotation
            Eigen::Matrix3d S = Eigen::Matrix3d::Identity();
            S(2,2) = -1;
            R = U * S * V.transpose();
        }

        // 2) Solve translation t from: R_a_i * t + t_a_i = R * t_b_i + t
        //    Rearranged: (R_a_i - I) * t = -t_a_i + R * t_b_i
        Eigen::MatrixXd A(3 * (int)A_list_.size(), 3);
        Eigen::VectorXd b(3 * (int)A_list_.size());

        for (size_t i = 0; i < A_list_.size(); ++i) {
            Eigen::Matrix3d R_a, R_b; Eigen::Vector3d t_a, t_b;
            decompose(A_list_[i], R_a, t_a);
            decompose(B_list_[i], R_b, t_b);

            Eigen::Matrix3d Ai = (R_a - Eigen::Matrix3d::Identity());
            Eigen::Vector3d bi = -t_a + R * t_b;

            A.block<3,3>(3*(int)i, 0) = Ai;
            b.segment<3>(3*(int)i)   = bi;
        }

        // least squares
        Eigen::Vector3d t = A.colPivHouseholderQr().solve(b);

        // 3) Pack X
        X_.setIdentity();
        X_.block<3,3>(0,0) = R;
        X_.block<3,1>(0,3) = t;

        // 4) loggin the residual
        struct Item { int i; double ang_deg; double terr_mm; };
        std::vector<Item> items;
        items.reserve(A_list_.size());

        for (size_t i = 0; i < A_list_.size(); ++i) {
            // SE(3) residual
            Eigen::Matrix<double,6,1> r = residual_se3(A_list_[i], B_list_[i], X_);

            // rotation part = axis-angle vector [rad], its norm is the angle
            double ang_deg = r.head<3>().norm() * 180.0 / M_PI;

            // translation part 
            double terr_mm = r.tail<3>().norm();

            items.push_back({static_cast<int>(i), ang_deg, terr_mm});
        }

        // sort by translation error descending
        std::sort(items.begin(), items.end(),
                  [](const Item& a, const Item& b){ return a.terr_mm > b.terr_mm; });

        ARMARX_INFO << "Top residuals (idx : rot[deg] / trans[mm])";
        for (const auto& it : items) {
            ARMARX_INFO << it.i << " : " << it.ang_deg << " / " << it.terr_mm;
        }


    }



    void Component::reject_outliers_by_residual(double k_rot, double k_trans)
    {
        using Vec6 = Eigen::Matrix<double,6,1>;
    
        const size_t N = A_list_.size();
        if (N == 0) {
            ARMARX_WARNING << "[hand-eye] no data for outlier rejection";
            return;
        }
    
        struct ResidualEntry {
            size_t idx;
            double res_rot_deg;
            double res_trans_mm;
            double A_rot_deg;
            double A_trans_mm;
            double B_rot_deg;
            double B_trans_mm;
        };
    
        std::vector<ResidualEntry> entries;
        entries.reserve(N);
    
        std::vector<double> rot_vals, trans_vals;
        rot_vals.reserve(N);
        trans_vals.reserve(N);
    
        // ============================================================
        // 1) Compute residuals
        // ============================================================
        for (size_t i = 0; i < N; ++i) {
        
            const auto &A = A_list_[i];
            const auto &B = B_list_[i];
    
            Vec6 r = residual_se3(A, B, X_);
    
            double res_rot_deg  = r.head<3>().norm() * 180.0/M_PI;
            double res_trans_mm = r.tail<3>().norm();
    
            double A_rot_deg    = so3_log(A.block<3,3>(0,0)).norm() * 180.0/M_PI;
            double B_rot_deg    = so3_log(B.block<3,3>(0,0)).norm() * 180.0/M_PI;
            double A_trans_mm   = A.block<3,1>(0,3).norm();
            double B_trans_mm   = B.block<3,1>(0,3).norm();
    
            entries.push_back({i, res_rot_deg, res_trans_mm, 
                                  A_rot_deg, A_trans_mm, B_rot_deg, B_trans_mm});
    
            rot_vals.push_back(res_rot_deg);
            trans_vals.push_back(res_trans_mm);
        }
    
        // ============================================================
        // 2) Compute MEDIAN and MAD (robust statistic)
        // ============================================================
        auto compute_mad = [&](const std::vector<double>& vals)
        {
            if (vals.empty()) return 0.0;
    
            double med = median(vals);
            std::vector<double> devs(vals.size());
            for (size_t i = 0; i < vals.size(); ++i)
                devs[i] = std::abs(vals[i] - med);
            
            return median(devs);   // MAD
        };
    
        double med_rot     = median(rot_vals);
        double med_trans   = median(trans_vals);
        double mad_rot     = compute_mad(rot_vals);
        double mad_trans   = compute_mad(trans_vals);
    
        ARMARX_INFO << " residual median:  rot=" << med_rot
                    << " deg, trans=" << med_trans << " mm";
        ARMARX_INFO << " residual MAD:     rot=" << mad_rot
                    << " deg, trans=" << mad_trans << " mm";
    
        // ============================================================
        // 3) Define thresholds with MAD (robust rule)
        //
        //    point is OUTLIER if:
        //       |x - median| > k * MAD
        //
        // ============================================================
        double rot_thresh   = k_rot   * mad_rot;
        double trans_thresh = k_trans * mad_trans;
    
        ARMARX_INFO << " outlier thresholds:  |rot - med| <= "
                    << rot_thresh << " deg,   |trans - med| <= "
                    << trans_thresh << " mm";
    
        // ============================================================
        // 4) Classify inliers / outliers
        // ============================================================
        std::vector<size_t> inlier_indices;
        std::vector<size_t> outlier_indices;
    
        for (const auto &e : entries) {
        
            bool bad_rot   = std::abs(e.res_rot_deg   - med_rot)   > rot_thresh;
            bool bad_trans = std::abs(e.res_trans_mm  - med_trans) > trans_thresh;
    
            if (bad_rot || bad_trans)
                outlier_indices.push_back(e.idx);
            else
                inlier_indices.push_back(e.idx);
        }
    
        ARMARX_INFO << "[hand-eye] inliers = " << inlier_indices.size()
                    << ", outliers = " << outlier_indices.size();
    
        // ============================================================
        // 5) Debugging logs
        // ============================================================
        std::sort(entries.begin(), entries.end(),
                  [](const ResidualEntry &a, const ResidualEntry &b) {
                      return a.res_trans_mm > b.res_trans_mm;
                  });
    
        ARMARX_INFO << "[hand-eye] Top residuals (idx : rot / trans)";
        for (const auto &e : entries) {
            ARMARX_INFO
                << e.idx
                << "  A: rot=" << e.A_rot_deg << " deg, |t|=" << e.A_trans_mm << " mm"
                << "  B: rot=" << e.B_rot_deg << " deg, |t|=" << e.B_trans_mm << " mm"
                << "  res: rot=" << e.res_rot_deg << " deg, trans=" << e.res_trans_mm << " mm";
        }
    
        // ============================================================
        // 6) Rebuild A/B lists with only inliers
        // ============================================================
        if (inlier_indices.size() == N) {
            ARMARX_INFO << "[hand-eye] no outliers removed";
            return;
        }
        if (inlier_indices.size() < 3) {
            ARMARX_WARNING << "[hand-eye] too few inliers after rejection; aborting";
            return;
        }
    
        std::vector<Eigen::Matrix4d> A_new, B_new;
        A_new.reserve(inlier_indices.size());
        B_new.reserve(inlier_indices.size());
    
        for (size_t idx : inlier_indices) {
            A_new.push_back(A_list_[idx]);
            B_new.push_back(B_list_[idx]);
        }
    
        A_list_.swap(A_new);
        B_list_.swap(B_new);
    
        ARMARX_INFO << "[hand-eye] after MAD-based rejection: "
                    << A_list_.size() << " pairs remain";
    }



    // void Component::reject_outliers_by_residual(double rot_factor, double trans_factor)
    // {
    //     using Vec6 = Eigen::Matrix<double,6,1>;

    //     const size_t N = A_list_.size();
    //     if (N == 0) {
    //         ARMARX_WARNING << "[hand-eye] no data for outlier rejection";
    //         return;
    //     }

    //     struct ResidualEntry {
    //         size_t idx;
    //         // residual (what optimizer sees)
    //         double res_rot_deg;
    //         double res_trans_mm;
    //         // relative motions A, B
    //         double A_rot_deg;
    //         double A_trans_mm;
    //         double B_rot_deg;
    //         double B_trans_mm;
    //     };

    //     std::vector<ResidualEntry> entries;
    //     entries.reserve(N);

    //     std::vector<double> rot_vals, trans_vals;
    //     rot_vals.reserve(N);
    //     trans_vals.reserve(N);

    //     // 1) compute per-pair residuals
    //     for (size_t i = 0; i < N; ++i) {
    //         const auto &A = A_list_[i];
    //         const auto &B = B_list_[i];

    //         Vec6 r = residual_se3(A, B, X_);  // [ω; v], ω in rad, v in mm
    //         double res_rot_deg   = r.head<3>().norm() * 180.0 / M_PI;
    //         double res_trans_mm  = r.tail<3>().norm();

    //         double A_rot_deg = so3_log(A_list_[i].block<3,3>(0,0)).norm() * 180.0/M_PI;
    //         double B_rot_deg = so3_log(B_list_[i].block<3,3>(0,0)).norm() * 180.0/M_PI;
    //         double A_trans_mm = A_list_[i].block<3,1>(0,3).norm();
    //         double B_trans_mm = B_list_[i].block<3,1>(0,3).norm();
            

    //         entries.push_back({i, res_rot_deg, res_trans_mm, A_rot_deg, A_trans_mm,
    //                                                                         B_rot_deg, B_trans_mm});
    //         rot_vals.push_back(res_rot_deg);
    //         trans_vals.push_back(res_trans_mm);
    //     }

    //     // 2) robust stats
    //     double med_rot   = median(rot_vals);
    //     double med_trans = median(trans_vals);

    //     ARMARX_INFO << " residual median: rot=" << med_rot
    //                 << " deg, trans=" << med_trans << " mm";

    //     double rot_thresh   = rot_factor   * med_rot;
    //     double trans_thresh = trans_factor * med_trans;

    //     ARMARX_INFO << " outlier thresholds: rot<="
    //                 << rot_thresh << " deg, trans<=" << trans_thresh << " mm";

    //     // 3) classify inliers / outliers
    //     std::vector<size_t> inlier_indices;
    //     std::vector<size_t> outlier_indices;

    //     for (const auto &e : entries) {
    //         bool bad_rot   = e.res_rot_deg   > rot_thresh;
    //         bool bad_trans = e.res_trans_mm  > trans_thresh;

    //         if (bad_rot || bad_trans) {
    //             outlier_indices.push_back(e.idx);
    //         } else {
    //             inlier_indices.push_back(e.idx);
    //         }
    //     }

    //     ARMARX_INFO << "[hand-eye] inliers: " << inlier_indices.size()
    //                 << ", outliers: " << outlier_indices.size();

    //     // 4) (optional) log top residuals for debugging
    //     std::sort(entries.begin(), entries.end(),
    //               [](const ResidualEntry &a, const ResidualEntry &b) {
    //                   return a.res_trans_mm > b.res_trans_mm;  // sort by translation desc
    //               });

    //     ARMARX_INFO << "[hand-eye] Top residuals (idx : rot[deg] / trans[mm])";
    //     for (const auto &e : entries) {
    //         ARMARX_INFO
    //             << e.idx
    //             << "  A: rot=" << e.A_rot_deg << " deg, |t|=" << e.A_trans_mm << " mm"
    //             << "  B: rot=" << e.B_rot_deg << " deg, |t|=" << e.B_trans_mm << " mm"
    //             << "  res: rot=" << e.res_rot_deg << " deg, trans=" << e.res_trans_mm << " mm";
    //     }

    //     // 5) rebuild A_list_ / B_list_ using only inliers
    //     if (inlier_indices.size() == N) {
    //         ARMARX_INFO << "[hand-eye] no outliers removed";
    //         return;
    //     }
    //     if (inlier_indices.size() < 3) {
    //         ARMARX_WARNING << "[hand-eye] too few inliers after rejection; aborting";
    //         return;
    //     }

    //     std::vector<Eigen::Matrix4d> A_new, B_new;
    //     A_new.reserve(inlier_indices.size());
    //     B_new.reserve(inlier_indices.size());

    //     for (size_t idx : inlier_indices) {
    //         A_new.push_back(A_list_[idx]);
    //         B_new.push_back(B_list_[idx]);
    //     }

    //     A_list_.swap(A_new);
    //     B_list_.swap(B_new);

    //     ARMARX_INFO << "[hand-eye] after outlier rejection: "
    //                 << A_list_.size() << " pairs remain";
    // }



    void Component::refine_x_nonlin(int max_iters, double rot_w, double trans_w)
    {
        Eigen::Matrix<double,6,6> W = Eigen::Matrix<double,6,6>::Identity();
        W.topLeftCorner<3,3>() *= rot_w;
        W.bottomRightCorner<3,3>() *= trans_w;

        double prev_cost = std::numeric_limits<double>::infinity();

        for (int it = 0; it < max_iters; ++it) {
            Eigen::Matrix<double,6,6> H = Eigen::Matrix<double,6,6>::Zero();
            Eigen::Matrix<double,6,1> g = Eigen::Matrix<double,6,1>::Zero();
            double cost = 0.0;
            int downweighted = 0;

            for (size_t i = 0; i < A_list_.size(); ++i) {
                const auto& A = A_list_[i];
                const auto& B = B_list_[i];
                Eigen::Matrix<double,6,1> r = residual_se3(A,B,X_);

                Eigen::Matrix<double,6,1> Wr = W * r;
                double nr = Wr.norm();

                // Huber weight
                const double huber_delta = 1.0;
                double w = (nr <= huber_delta) ? 1.0 : (huber_delta / nr);
                if (w < 1.0) ++downweighted;

                Eigen::Matrix<double,6,6> Ji = numeric_jacobian(A,B,X_, r);
                Eigen::Matrix<double,6,6> Jw = W * Ji;

                H += w * (Jw.transpose() * Jw);
                g += w * (Jw.transpose() * (W * r));
                cost += w * (Wr.squaredNorm());
            }

            // Solve step
            Eigen::JacobiSVD<Eigen::Matrix<double,6,6>> svd(H, Eigen::ComputeFullU | Eigen::ComputeFullV);
            const auto& svals = svd.singularValues();
            double cond = (svals.minCoeff() > 0) ? (svals.maxCoeff()/svals.minCoeff()) : std::numeric_limits<double>::infinity();

            Eigen::Matrix<double,6,1> xi = - svd.solve(g);

            // Log pre-update stats
            auto stats_before = residual_stats_once(A_list_, B_list_, X_);
            const double angle_deg = xi.head<3>().norm() * 180.0/M_PI;
            const double trans_step = xi.tail<3>().norm();
            const double delta_cost = prev_cost - cost;

            ARMARX_INFO << "[hand-eye refine] it=" << it
                        << " cost=" << cost
                        << " dcost=" << delta_cost
                        << " step(rot_deg=" << angle_deg
                        << ", trans=" << trans_step << " mm)"
                        << " res(mean_rot=" << stats_before.rot_mean_deg
                        << " deg, max_rot=" << stats_before.rot_max_deg
                        << " deg, mean_t=" << stats_before.trans_mean
                        << " mm, max_t=" << stats_before.trans_max
                        << " mm)"
                        << " downweighted=" << downweighted << "/" << A_list_.size()
                        << " cond(H)=" << cond;

            // Retract on SE(3)
            Eigen::Matrix4d dX = se3_exp(xi);
            X_ = dX * X_;

            prev_cost = cost;

            if (xi.norm() < 1e-9) {
                ARMARX_INFO << "[hand-eye refine] converged: small step (||xi||=" << xi.norm() << ")";
                break;
            }
            if (!std::isfinite(cost) || !std::isfinite(cond)) {
                ARMARX_WARNING << "[hand-eye refine] non-finite cost/condition; stopping.";
                break;
            }
        }

        // (optional) project rotation back to SO(3) as you already do
        Eigen::Matrix3d R = X_.topLeftCorner<3,3>();
        Eigen::JacobiSVD<Eigen::Matrix3d> svdR(R, Eigen::ComputeFullU | Eigen::ComputeFullV);
        Eigen::Matrix3d Rp = svdR.matrixU() * svdR.matrixV().transpose();
        if (Rp.determinant() < 0) {
            Eigen::Matrix3d S = Eigen::Matrix3d::Identity(); S(2,2) = -1;
            Rp = svdR.matrixU() * S * svdR.matrixV().transpose();
        }
        X_.topLeftCorner<3,3>() = Rp;

        // Final summary
        auto stats_after = residual_stats_once(A_list_, B_list_, X_);
        ARMARX_INFO << "[hand-eye refine] final residuals: mean_rot=" << stats_after.rot_mean_deg
                    << " deg, max_rot=" << stats_after.rot_max_deg
                    << " deg, mean_t=" << stats_after.trans_mean
                    << " mm, max_t=" << stats_after.trans_max << " mm";
    }




    // ---------- save result JSON ----------
    void Component::save_result() const
    {
        namespace fs = std::filesystem;

        fs::path out_path = extrinsic_tranform_json_;
        if (out_path.empty()) {
            out_path = fs::current_path() / "X_result.json";
        } else if (fs::is_directory(out_path)) {
            out_path /= "X_result.json";
        }

        const Eigen::Matrix4d X_inv = X_.cast<double>().inverse();
        const Eigen::Matrix3d R     = X_inv.block<3,3>(0,0);
        const Eigen::Vector3d t     = X_inv.block<3,1>(0,3);


        Eigen::Quaterniond q(R);

        // RPY (ZYX) via your MathTools helper
        const Eigen::Vector3f rpy_rad_f = VirtualRobot::MathTools::eigen4f2rpy(X_inv.cast<float>()); // [roll,pitch,yaw] in rad
        const Eigen::Vector3d rpy_rad   = rpy_rad_f.cast<double>();
        auto rad2deg = [](double r){ return r * 180.0 / M_PI; };
        const Eigen::Vector3d rpy_deg   = rpy_rad.unaryExpr(rad2deg);

        // Build one pretty line: "roll X deg (Y rad), pitch ..., yaw ..."
        std::ostringstream oss;
        oss.setf(std::ios::fixed);
        oss << std::setprecision(6)
            << "roll "  << rpy_deg[0] << " deg (" << rpy_rad[0] << " rad), "
            << "pitch " << rpy_deg[1] << " deg (" << rpy_rad[1] << " rad), "
            << "yaw "   << rpy_deg[2] << " deg (" << rpy_rad[2] << " rad)";
        const std::string rpy_line = oss.str();

        nlohmann::ordered_json out;
        out["info"] = "X is Calibration in Base (^Base T_Calibration). Translation in mm. RPY is ZYX (roll,pitch,yaw).";
        out["X"] = {
            { "matrix", {
                { X_inv(0,0), X_inv(0,1), X_inv(0,2), X_inv(0,3) },
                { X_inv(1,0), X_inv(1,1), X_inv(1,2), X_inv(1,3) },
                { X_inv(2,0), X_inv(2,1), X_inv(2,2), X_inv(2,3) },
                { X_inv(3,0), X_inv(3,1), X_inv(3,2), X_inv(3,3) }
            }},
            { "rotation_quaternion", { q.w(), q.x(), q.y(), q.z() } },  // (w,x,y,z)
            { "translation",          { t.x(),  t.y(),  t.z() } },      // mm
            { "rpy", rpy_line }
        };

        std::ofstream ofs(out_path);
        if (!ofs) {
            // handle error: throw, log, or return a status
            // throw std::runtime_error("Failed to open " + out_path.string());
            return;
        }
        ofs << out.dump(2) << '\n';

    }


    component_tutorials::components::hand_eye_data_collector::Component::res_stats_t Component::residual_stats_once(const std::vector<Eigen::Matrix4d>& A_list,
                                                                                                                    const std::vector<Eigen::Matrix4d>& B_list,
                                                                                                                    const Eigen::Matrix4d& X){
        res_stats_t s;
        const double rad2deg = 180.0/M_PI;
        double rsum = 0, tsum = 0;
        for (size_t i=0; i<A_list.size(); ++i) {
            Eigen::Matrix<double,6,1> r = residual_se3(A_list[i], B_list[i], X);
            double r_rot = r.head<3>().norm() * rad2deg;
            double r_trans = r.tail<3>().norm();
            rsum += r_rot;  tsum += r_trans;
            s.rot_max_deg = std::max(s.rot_max_deg, r_rot);
            s.trans_max   = std::max(s.trans_max,   r_trans);
        }
        size_t N = A_list.size();
        s.rot_mean_deg = (N>0) ? rsum/N : 0;
        s.trans_mean   = (N>0) ? tsum/N : 0;
        return s;
    }


    ARMARX_REGISTER_COMPONENT_EXECUTABLE(Component, Component::GetDefaultName());

}  // namespace component_tutorials::components::hand_eye_data_collector
