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

                onLocalizationResult(ArmarkerInCalibrationDirect);

                {
                    std::lock_guard<std::mutex> lk(mtx_);
                    markerTsLatestUs_ = ts_us;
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


    void Component::onLocalizationResult(const Eigen::Matrix4f& markerPoseInCamera)
    {
        std::lock_guard<std::mutex> lk(mtx_);
        markerInCameraLatest_ = markerPoseInCamera; // T_C->M
    }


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

            // We require both: latest T_C->M and current T_B->N from robot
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

            // Compute B = T_B->N from current robot state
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
            load_json();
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

    Eigen::Vector3d Component::rot_log(const Eigen::Matrix3d& R)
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
    void Component::load_json()
    {
        std::lock_guard<std::mutex> lk(mtx_);

        std::ifstream ifs(outputJsonPath);
        if (!ifs) {
            throw std::runtime_error("Cannot open JSON input: " + outputJsonPath);
        }
        nlohmann::json j; ifs >> j;

        A_list_.clear();
        B_list_.clear();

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

            // compute relatives
            A_list_.clear();
            B_list_.clear();
            for (size_t i = 1; i < A_abs.size(); ++i) {
                Eigen::Matrix4d A_rel = A_abs[i] * A_abs[i-1].inverse();
                Eigen::Matrix4d B_rel = B_abs[i].inverse() * B_abs[i-1];
                A_list_.push_back(A_rel);
                B_list_.push_back(B_rel);
            }
        }
        else {
            throw std::runtime_error("Unsupported JSON layout for hand-eye data");
        }

        if (A_list_.size() < 2)
            throw std::runtime_error("Not enough sample for relative motion pairs (need >= 2)");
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
            alpha.push_back(rot_log(R_a));
            beta.push_back(rot_log(R_b));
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

        // // 4) Residual check: AX ≈ XB
        // double rot_rms = 0.0, trans_rms = 0.0;

        // for (size_t i = 0; i < A_list_.size(); ++i) {
        //     Eigen::Matrix4d AX = A_list_[i] * X_;
        //     Eigen::Matrix4d XB = X_ * B_list_[i];

        //     // rotation error
        //     Eigen::Matrix3d R_err = AX.block<3,3>(0,0).transpose() * XB.block<3,3>(0,0);
        //     double angle = std::acos(std::clamp(0.5*(R_err.trace()-1), -1.0, 1.0)); // radians
        //     rot_rms += angle*angle;

        //     // translation error
        //     Eigen::Vector3d t_err = AX.block<3,1>(0,3) - XB.block<3,1>(0,3);
        //     trans_rms += t_err.squaredNorm();
        // }

        // rot_rms   = std::sqrt(rot_rms / A_list_.size()) * 180.0 / M_PI; // degrees
        // trans_rms = std::sqrt(trans_rms / A_list_.size()); // in your units (m or mm)

        // ARMARX_INFO << "Residual rotation RMS: " << rot_rms << " deg\n";
        // ARMARX_INFO << "Residual translation RMS: " << trans_rms << " [unit]\n";

        struct Item { int i; double ang_deg; double terr_mm; };
        std::vector<Item> items;
        for (size_t i = 0; i < A_list_.size(); ++i) {
            Eigen::Matrix4d AX = A_list_[i] * X_;
            Eigen::Matrix4d XB = X_ * B_list_[i];

            Eigen::Matrix3d R_err = AX.block<3,3>(0,0).transpose() * XB.block<3,3>(0,0);
            double c = 0.5 * (R_err.trace() - 1.0);
            c = std::min(1.0, std::max(-1.0, c));
            double ang_deg = std::acos(c) * 180.0 / M_PI;

            Eigen::Vector3d t_err = AX.block<3,1>(0,3) - XB.block<3,1>(0,3);
            double terr_mm = t_err.norm(); // your data are mm

            items.push_back({(int)i, ang_deg, terr_mm});
        }
        // sort by translation error descending
        std::sort(items.begin(), items.end(), [](auto& a, auto& b){ return a.terr_mm > b.terr_mm; });

        ARMARX_INFO << "Top residuals (idx : rot[deg] / trans[mm])";
        for (auto& it : items) {
            ARMARX_INFO << it.i << " : " << it.ang_deg << " / " << it.terr_mm;
        }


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


    ARMARX_REGISTER_COMPONENT_EXECUTABLE(Component, Component::GetDefaultName());

}  // namespace component_tutorials::components::hand_eye_data_collector
