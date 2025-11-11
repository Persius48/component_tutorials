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
 * @package    component_tutorials::ArmarXObjects::hand_eye_from_json
 * @author     ol1584_islam ( ol1584_islam at partner dot kit dot edu )
 * @date       2025
 * @copyright  http://www.gnu.org/licenses/gpl-2.0.txt
 *             GNU General Public License
 */


#include "Component.h"
#include <fstream>
#include <stdexcept>
#include <nlohmann/json.hpp>

using json = nlohmann::json;


#include <ArmarXCore/libraries/DecoupledSingleComponent/Decoupled.h>


namespace component_tutorials::components::hand_eye_from_json
{

    const std::string
    Component::defaultName = "HandEyeFromJson";


    armarx::PropertyDefinitionsPtr
    Component::createPropertyDefinitions()
    {
        armarx::PropertyDefinitionsPtr def = new armarx::ComponentPropertyDefinitions(getConfigIdentifier());

        
        def->optional(
            json_input_path_,
            "p.handeye.JsonInputPath",
            "Path to JSON containing A/B matrices for hand–eye calibration."
        );

        def->optional(
            json_output_path_,
            "p.handeye.JsonOutputPath",
            "Optional path to write solved X (as JSON)."
        );
        return def;
    }


    void
    Component::onInitComponent()
    {
        // Topics and properties defined above are automagically registered.

        // Keep debug observer data until calling `sendDebugObserverBatch()`.
        // (Requires the armarx::DebugObserverComponentPluginUser.)
        // setDebugObserverBatchModeEnabled(true);
    }


    void
    Component::onConnectComponent()
    {
        load_json();
        solve_AX_equals_XB();
        save_result();

    }


    void
    Component::onDisconnectComponent()
    {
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

        std::ifstream ifs(json_input_path_);
        if (!ifs) {
            throw std::runtime_error("Cannot open JSON input: " + json_input_path_);
        }
        json j; ifs >> j;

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
    }

    // ---------- save result JSON ----------
    void Component::save_result() const
    {
        namespace fs = std::filesystem;

        fs::path out_path = json_output_path_;
        if (out_path.empty()) {
            out_path = fs::current_path() / "X_result.json";
        } else if (fs::is_directory(out_path)) {
            out_path /= "X_result.json";
        }

         // build JSON
        json out;
        const auto& R = X_.block<3,3>(0,0);
        const auto& t = X_.block<3,1>(0,3);

        // optional: validate/orthonormalize R here

        Eigen::Quaterniond q(R);

        out["X"] = {
            { "matrix", {
                { X_(0,0), X_(0,1), X_(0,2), X_(0,3) },
                { X_(1,0), X_(1,1), X_(1,2), X_(1,3) },
                { X_(2,0), X_(2,1), X_(2,2), X_(2,3) },
                { X_(3,0), X_(3,1), X_(3,2), X_(3,3) }
            }},
            { "rotation_quaternion", { q.w(), q.x(), q.y(), q.z() } },
            { "translation", { t.x(), t.y(), t.z() } }
        };

        std::ofstream ofs(out_path);
        if (!ofs) {
            // handle error: throw, log, or return a status
            // throw std::runtime_error("Failed to open " + out_path.string());
            return;
        }
        ofs << out.dump(2) << '\n';
        std::cout<< "reached here successfully"<< std::endl;

    }




    ARMARX_REGISTER_COMPONENT_EXECUTABLE(Component, Component::GetDefaultName());

}  // namespace component_tutorials::components::hand_eye_from_json
