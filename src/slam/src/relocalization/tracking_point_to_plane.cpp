// CPU-only extraction of src/loop/loop_verifier.cpp Point-to-Plane V2.
// Keep the loop verifier untouched. This file is linked only into relocalization.
#include "fr_slam/relocalization/tracking_point_to_plane.hpp"
#include "fr_slam/loop/loop_verifier.hpp"
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <vector>
#include <Eigen/Eigenvalues>

namespace {
    constexpr double kPi = 3.14159265358979323846;
    constexpr int kShadowPlaneKnn = 5;
    constexpr double kShadowMaxPlaneFitError = 0.15;
    constexpr double kShadowMinimumScaleRange = 1.0;
    constexpr double kShadowMaximumScaleRange = 50.0;
    constexpr double kShadowRelativeEigenvalueFloor = 0.01;
    constexpr std::size_t kShadowMinimumCorrespondences = 50;

    constexpr double kLoopP2PlaneNumericalDampingRatio = 1.0e-6;
    constexpr std::size_t kLoopP2PlaneMinimumCorrespondences = 50;
    struct PreparedSource
    {
        pcl::PointCloud<pcl::PointXYZI>::ConstPtr cloud;
    };

    struct PreparedTarget
    {
        pcl::PointCloud<pcl::PointXYZI>::ConstPtr cloud;
        pcl::search::KdTree<pcl::PointXYZI>::Ptr kdtree;
    };
    bool FitShadowPlane(
        const pcl::PointCloud<pcl::PointXYZI>::ConstPtr &target,
        const std::vector<int> &neighbor_indices,
        Eigen::Vector3d &plane_point,
        Eigen::Vector3d &plane_normal)
    {
        if (!target ||
            neighbor_indices.size() < 3)
        {
            return false;
        }

        Eigen::Vector3d centroid =
            Eigen::Vector3d::Zero();

        for (const int index : neighbor_indices)
        {
            if (index < 0 ||
                static_cast<std::size_t>(index) >= target->size())
            {
                return false;
            }

            const pcl::PointXYZI &point =
                target->points[static_cast<std::size_t>(index)];

            centroid +=
                Eigen::Vector3d(
                    static_cast<double>(point.x),
                    static_cast<double>(point.y),
                    static_cast<double>(point.z));
        }

        centroid /=
            static_cast<double>(
                neighbor_indices.size());

        Eigen::Matrix3d covariance =
            Eigen::Matrix3d::Zero();

        for (const int index : neighbor_indices)
        {
            const pcl::PointXYZI &point =
                target->points[static_cast<std::size_t>(index)];

            const Eigen::Vector3d p(
                static_cast<double>(point.x),
                static_cast<double>(point.y),
                static_cast<double>(point.z));

            const Eigen::Vector3d delta =
                p - centroid;

            covariance.noalias() +=
                delta * delta.transpose();
        }

        covariance /=
            static_cast<double>(
                neighbor_indices.size());

        Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d>
            eigen_solver(
                covariance,
                Eigen::ComputeEigenvectors);

        if (eigen_solver.info() !=
            Eigen::Success)
        {
            return false;
        }

        Eigen::Vector3d normal =
            eigen_solver
                .eigenvectors()
                .col(0);

        const double normal_norm =
            normal.norm();

        if (!std::isfinite(normal_norm) ||
            normal_norm < 1.0e-12)
        {
            return false;
        }

        normal /= normal_norm;

        // Match the frontend plane-validity idea: all K neighbours must lie close
        // to the fitted plane.  This is diagnostic only and does not reject ICP.
        for (const int index : neighbor_indices)
        {
            const pcl::PointXYZI &point =
                target->points[static_cast<std::size_t>(index)];

            const Eigen::Vector3d p(
                static_cast<double>(point.x),
                static_cast<double>(point.y),
                static_cast<double>(point.z));

            const double distance =
                std::abs(
                    normal.dot(
                        p - centroid));

            if (!std::isfinite(distance) ||
                distance > kShadowMaxPlaneFitError)
            {
                return false;
            }
        }

        plane_point = centroid;
        plane_normal = normal;

        return true;
    }

    double MedianValue(
        std::vector<double> values)
    {
        if (values.empty())
        {
            return std::numeric_limits<double>::quiet_NaN();
        }

        const std::size_t middle =
            values.size() / 2;

        std::nth_element(
            values.begin(),
            values.begin() +
                static_cast<std::ptrdiff_t>(middle),
            values.end());

        double median =
            values[middle];

        if (values.size() % 2 == 0)
        {
            const double lower =
                *std::max_element(
                    values.begin(),
                    values.begin() +
                        static_cast<std::ptrdiff_t>(middle));

            median =
                0.5 *
                (lower + median);
        }

        return median;
    }
    struct LoopP2PlaneIterationDiagnostic
    {
        bool valid = false;
        bool ground_active = false;
        bool trusted_seed_prior = false;

        std::size_t correspondences = 0;
        std::size_t plane_fit_failures = 0;
        std::size_t downweighted = 0;

        std::size_t ground_correspondences = 0;
        std::size_t ground_downweighted = 0;

        std::size_t geometry_weak_directions = 0;
        std::size_t prior_directions = 0;
        std::size_t suppressed_directions = 0;

        double raw_rmse =
            std::numeric_limits<double>::infinity();

        double robust_rmse =
            std::numeric_limits<double>::infinity();

        double median_range =
            std::numeric_limits<double>::quiet_NaN();

        double scale_L =
            std::numeric_limits<double>::quiet_NaN();

        double condition_number =
            std::numeric_limits<double>::infinity();

        double total_condition_number =
            std::numeric_limits<double>::infinity();

        Eigen::Matrix<double, 6, 1> eigenvalues =
            Eigen::Matrix<double, 6, 1>::Zero();

        Eigen::Matrix<double, 6, 1> relative_eigenvalues =
            Eigen::Matrix<double, 6, 1>::Zero();

        Eigen::Matrix<double, 6, 6> eigenvectors =
            Eigen::Matrix<double, 6, 6>::Identity();

        Eigen::Matrix<double, 6, 6> parameter_unscale =
            Eigen::Matrix<double, 6, 6>::Identity();

        // IMPORTANT: this vector lives in normalized coordinates:
        // [L*rx, L*ry, L*rz, tx, ty, tz].
        Eigen::Matrix<double, 6, 1> weakest_direction_normalized =
            Eigen::Matrix<double, 6, 1>::Zero();

        Eigen::Matrix<double, 6, 1> total_relative_eigenvalues =
            Eigen::Matrix<double, 6, 1>::Zero();
    };

    Eigen::Vector3d RotationLogVector(
        const Eigen::Matrix3d &rotation)
    {
        if (!rotation.allFinite())
        {
            return Eigen::Vector3d::Zero();
        }

        Eigen::AngleAxisd angle_axis(rotation);

        const double angle =
            angle_axis.angle();

        const Eigen::Vector3d axis =
            angle_axis.axis();

        if (!std::isfinite(angle) ||
            !axis.allFinite() ||
            std::abs(angle) < 1.0e-12)
        {
            return Eigen::Vector3d::Zero();
        }

        return angle * axis;
    }

    bool AnalyzeLoopP2PlaneHessianV2(
        const Eigen::Matrix<double, 6, 6> &H_geometry,
        const std::vector<double> &correspondence_ranges,
        const LoopVerifierConfig &config,
        LoopP2PlaneIterationDiagnostic &diagnostic)
    {
        if (!H_geometry.allFinite() ||
            correspondence_ranges.empty())
        {
            return false;
        }

        diagnostic.median_range =
            MedianValue(
                correspondence_ranges);

        if (!std::isfinite(diagnostic.median_range) ||
            diagnostic.median_range <= 0.0)
        {
            return false;
        }

        diagnostic.scale_L =
            std::clamp(
                diagnostic.median_range,
                kShadowMinimumScaleRange,
                kShadowMaximumScaleRange);

        diagnostic.parameter_unscale.setIdentity();

        const double inverse_scale =
            1.0 /
            diagnostic.scale_L;

        // delta_raw = parameter_unscale * delta_normalized.
        diagnostic.parameter_unscale(0, 0) = inverse_scale;
        diagnostic.parameter_unscale(1, 1) = inverse_scale;
        diagnostic.parameter_unscale(2, 2) = inverse_scale;

        Eigen::Matrix<double, 6, 6> H_analysis =
            diagnostic.parameter_unscale.transpose() *
            H_geometry *
            diagnostic.parameter_unscale;

        H_analysis =
            0.5 *
            (H_analysis +
             H_analysis.transpose());

        if (!H_analysis.allFinite())
        {
            return false;
        }

        Eigen::SelfAdjointEigenSolver<
            Eigen::Matrix<double, 6, 6>>
            eigen_solver(
                H_analysis,
                Eigen::ComputeEigenvectors);

        if (eigen_solver.info() !=
            Eigen::Success)
        {
            return false;
        }

        diagnostic.eigenvalues =
            eigen_solver.eigenvalues();

        diagnostic.eigenvectors =
            eigen_solver.eigenvectors();

        if (!diagnostic.eigenvalues.allFinite() ||
            !diagnostic.eigenvectors.allFinite())
        {
            return false;
        }

        const double lambda_min =
            diagnostic.eigenvalues(0);

        const double lambda_max =
            diagnostic.eigenvalues(5);

        if (!std::isfinite(lambda_max) ||
            lambda_max <= 1.0e-12)
        {
            return false;
        }

        diagnostic.relative_eigenvalues =
            diagnostic.eigenvalues /
            lambda_max;

        if (!diagnostic.relative_eigenvalues.allFinite())
        {
            return false;
        }

        if (std::isfinite(lambda_min) &&
            lambda_min > 1.0e-12)
        {
            diagnostic.condition_number =
                lambda_max /
                lambda_min;
        }

        diagnostic.weakest_direction_normalized =
            diagnostic.eigenvectors.col(0);

        diagnostic.geometry_weak_directions = 0;

        for (int i = 0;
             i < 6;
             ++i)
        {
            if (diagnostic.relative_eigenvalues(i) <
                config.degeneracy_weak_relative_threshold)
            {
                ++diagnostic.geometry_weak_directions;
            }
        }

        diagnostic.valid = true;
        return true;
    }

    bool RunPointToPlaneGaussNewtonV2(
        const PreparedSource &source,
        const PreparedTarget &target,
        const Eigen::Isometry3d &initial_guess,
        bool enable_trusted_seed_prior,
        const LoopVerifierConfig &config,
        Eigen::Isometry3d &T_target_source,
        std::size_t &iterations_completed,
        bool &stopped_by_increment,
        bool &stopped_by_fitness,
        fr_tracking::PlaneDiagnostics &output)
    {
        T_target_source =
            initial_guess;

        iterations_completed = 0;
        stopped_by_increment = false;
        stopped_by_fitness = false;

        if (!source.cloud ||
            !target.cloud ||
            !target.kdtree ||
            source.cloud->empty() ||
            target.cloud->empty() ||
            !initial_guess.matrix().allFinite())
        {
            return false;
        }

        const double maximum_squared_distance =
            config.max_correspondence_distance *
            config.max_correspondence_distance;

        const double increment_epsilon =
            std::sqrt(
                std::max(
                    config.transformation_epsilon,
                    1.0e-16));

        const double ground_normal_cosine_threshold =
            std::cos(
                config.ground_normal_max_tilt_deg *
                kPi /
                180.0);

        double previous_raw_rmse =
            std::numeric_limits<double>::infinity();

        bool solved_at_least_once = false;

        std::vector<int> neighbor_indices(
            static_cast<std::size_t>(
                kShadowPlaneKnn));

        std::vector<float> neighbor_squared_distances(
            static_cast<std::size_t>(
                kShadowPlaneKnn));
        for (std::size_t iteration = 0;
             iteration < config.max_iterations;
             ++iteration)
        {
            Eigen::Matrix<double, 6, 6> H_geometry =
                Eigen::Matrix<double, 6, 6>::Zero();

            Eigen::Matrix<double, 6, 1> b_geometry =
                Eigen::Matrix<double, 6, 1>::Zero();

            Eigen::Matrix<double, 6, 6> H_ground =
                Eigen::Matrix<double, 6, 6>::Zero();

            Eigen::Matrix<double, 6, 1> b_ground =
                Eigen::Matrix<double, 6, 1>::Zero();

            double raw_squared_error_sum = 0.0;
            double robust_squared_error_sum = 0.0;
            double robust_weight_sum = 0.0;

            LoopP2PlaneIterationDiagnostic diagnostic;
            diagnostic.trusted_seed_prior =
                enable_trusted_seed_prior &&
                config.enable_weak_direction_seed_prior;

            std::vector<double> correspondence_ranges;
            correspondence_ranges.reserve(
                source.cloud->size());

            const Eigen::Vector3d sensor_origin_target =
                T_target_source.translation();

            for (std::size_t qi = 0U;
                 qi < source.cloud->size();
                 ++qi)
            {
                const pcl::PointXYZI &source_point =
                    source.cloud->points[qi];


                const Eigen::Vector3d p_source(
                    static_cast<double>(
                        source_point.x),
                    static_cast<double>(
                        source_point.y),
                    static_cast<double>(
                        source_point.z));


                const Eigen::Vector3d p_target =
                    T_target_source *
                    p_source;


                if (!p_target.allFinite())
                {
                    continue;
                }


                pcl::PointXYZI query;

                query.x =
                    static_cast<float>(
                        p_target.x());

                query.y =
                    static_cast<float>(
                        p_target.y());

                query.z =
                    static_cast<float>(
                        p_target.z());


                const int found =
                    target.kdtree->nearestKSearch(
                        query,
                        kShadowPlaneKnn,
                        neighbor_indices,
                        neighbor_squared_distances);


                if (found <
                    kShadowPlaneKnn)
                {
                    continue;
                }


                const double nearest_squared_distance =
                    static_cast<double>(
                        neighbor_squared_distances[0]);


                if (!std::isfinite(
                        nearest_squared_distance) ||
                    nearest_squared_distance >
                        maximum_squared_distance)
                {
                    continue;
                }


                Eigen::Vector3d plane_point;
                Eigen::Vector3d plane_normal;


                if (!FitShadowPlane(
                        target.cloud,
                        neighbor_indices,
                        plane_point,
                        plane_normal))
                {
                    ++diagnostic.plane_fit_failures;
                    continue;
                }


                const double residual =
                    plane_normal.dot(
                        p_target -
                        plane_point);


                if (!std::isfinite(residual) ||
                    std::abs(residual) >
                        config.point_to_plane_max_residual)
                {
                    continue;
                }


                const Eigen::Vector3d
                    lever_arm_target =
                        p_target -
                        sensor_origin_target;


                if (!lever_arm_target.allFinite())
                {
                    continue;
                }


                // Sensor-centered perturbation.
                // Order = [rx ry rz tx ty tz].
                Eigen::Matrix<double, 1, 6> J =
                    Eigen::Matrix<double, 1, 6>::
                        Zero();


                J.block<1,3>(0,0) =
                    lever_arm_target.cross(
                        plane_normal)
                        .transpose();


                J.block<1,3>(0,3) =
                    plane_normal.transpose();


                const double absolute_residual =
                    std::abs(residual);


                double huber_weight = 1.0;


                if (absolute_residual >
                        config.point_to_plane_huber_delta &&
                    absolute_residual >
                        1.0e-12)
                {
                    huber_weight =
                        config.point_to_plane_huber_delta /
                        absolute_residual;

                    ++diagnostic.downweighted;
                }


                H_geometry.noalias() +=
                    huber_weight *
                    J.transpose() *
                    J;


                b_geometry.noalias() +=
                    huber_weight *
                    J.transpose() *
                    residual;


                raw_squared_error_sum +=
                    residual *
                    residual;


                robust_squared_error_sum +=
                    huber_weight *
                    residual *
                    residual;


                robust_weight_sum +=
                    huber_weight;


                const double range =
                    lever_arm_target.norm();


                if (std::isfinite(range) &&
                    range > 1.0e-9)
                {
                    correspondence_ranges.push_back(
                        range);
                }


                ++diagnostic.correspondences;


                // ------------------------------------------------
                // Exact existing Ground branch.
                // Preserve [roll,pitch,z].
                // ------------------------------------------------

                if (config.enable_ground_constraint &&
                    std::abs(
                        plane_normal.z()) >=
                        ground_normal_cosine_threshold &&
                    lever_arm_target.z() <=
                        -config.ground_min_below_sensor_m &&
                    absolute_residual <=
                        config.ground_max_residual)
                {
                    Eigen::Matrix<double, 1, 6>
                        J_ground =
                            J;


                    J_ground(0,2) = 0.0;
                    J_ground(0,3) = 0.0;
                    J_ground(0,4) = 0.0;


                    double ground_robust_weight =
                        1.0;


                    if (absolute_residual >
                            config.ground_huber_delta &&
                        absolute_residual >
                            1.0e-12)
                    {
                        ground_robust_weight =
                            config.ground_huber_delta /
                            absolute_residual;

                        ++diagnostic.ground_downweighted;
                    }


                    const double final_ground_weight =
                        config.ground_weight *
                        ground_robust_weight;


                    H_ground.noalias() +=
                        final_ground_weight *
                        J_ground.transpose() *
                        J_ground;


                    b_ground.noalias() +=
                        final_ground_weight *
                        J_ground.transpose() *
                        residual;


                    ++diagnostic.ground_correspondences;
                }
            }
            if (diagnostic.correspondences <
                    kLoopP2PlaneMinimumCorrespondences ||
                !H_geometry.allFinite() ||
                !b_geometry.allFinite())
            {
                return false;
            }

            diagnostic.ground_active =
                config.enable_ground_constraint &&
                diagnostic.ground_correspondences >=
                    config.min_ground_correspondences;

            if (!diagnostic.ground_active)
            {
                H_ground.setZero();
                b_ground.setZero();
            }

            diagnostic.raw_rmse =
                std::sqrt(
                    raw_squared_error_sum /
                    static_cast<double>(
                        diagnostic.correspondences));

            if (robust_weight_sum > 0.0)
            {
                diagnostic.robust_rmse =
                    std::sqrt(
                        robust_squared_error_sum /
                        robust_weight_sum);
            }

            if (!AnalyzeLoopP2PlaneHessianV2(
                    H_geometry,
                    correspondence_ranges,
                    config,
                    diagnostic))
            {
                return false;
            }

            // Geometry and Ground are converted to the same normalized space.
            Eigen::Matrix<double, 6, 6> H_total_analysis =
                diagnostic.parameter_unscale.transpose() *
                (H_geometry + H_ground) *
                diagnostic.parameter_unscale;

            Eigen::Matrix<double, 6, 1> b_total_analysis =
                diagnostic.parameter_unscale.transpose() *
                (b_geometry + b_ground);

            H_total_analysis =
                0.5 *
                (H_total_analysis +
                 H_total_analysis.transpose());

            // ------------------------------------------------------------
            // Weak-direction seed prior.
            //
            // The prior is added ONLY when the caller explicitly marks this
            // initial guess trusted, and ONLY along eigenvectors that geometry
            // itself says are weak.  It never constrains a strong geometry
            // direction.
            // ------------------------------------------------------------
            if (diagnostic.trusted_seed_prior)
            {
                Eigen::Matrix<double, 6, 1> seed_error_raw =
                    Eigen::Matrix<double, 6, 1>::Zero();

                seed_error_raw.head<3>() =
                    RotationLogVector(
                        T_target_source.rotation() *
                        initial_guess.rotation().transpose());

                seed_error_raw.tail<3>() =
                    T_target_source.translation() -
                    initial_guess.translation();

                Eigen::Matrix<double, 6, 1> seed_error_analysis =
                    seed_error_raw;

                seed_error_analysis.head<3>() *=
                    diagnostic.scale_L;

                const double geometry_lambda_max =
                    diagnostic.eigenvalues(5);

                const double target_relative =
                    std::max(
                        config.degeneracy_weak_relative_threshold,
                        config.weak_direction_prior_target_relative);

                const double target_information =
                    target_relative *
                    geometry_lambda_max;

                for (int i = 0;
                     i < 6;
                     ++i)
                {
                    const double relative_lambda =
                        diagnostic.relative_eigenvalues(i);

                    if (!std::isfinite(relative_lambda) ||
                        relative_lambda >=
                            config.degeneracy_weak_relative_threshold)
                    {
                        continue;
                    }

                    const double missing_information =
                        std::max(
                            0.0,
                            target_information -
                                diagnostic.eigenvalues(i));

                    const double prior_information =
                        config.weak_direction_prior_gain *
                        missing_information;

                    if (!std::isfinite(prior_information) ||
                        prior_information <= 0.0)
                    {
                        continue;
                    }

                    const Eigen::Matrix<double, 6, 1> direction =
                        diagnostic.eigenvectors.col(i);

                    const double projected_seed_error =
                        direction.dot(
                            seed_error_analysis);

                    H_total_analysis.noalias() +=
                        prior_information *
                        direction *
                        direction.transpose();

                    b_total_analysis.noalias() +=
                        prior_information *
                        direction *
                        projected_seed_error;

                    ++diagnostic.prior_directions;
                }
            }

            H_total_analysis =
                0.5 *
                (H_total_analysis +
                 H_total_analysis.transpose());

            if (!H_total_analysis.allFinite() ||
                !b_total_analysis.allFinite())
            {
                return false;
            }

            Eigen::SelfAdjointEigenSolver<
                Eigen::Matrix<double, 6, 6>>
                total_solver(
                    H_total_analysis,
                    Eigen::ComputeEigenvectors);

            if (total_solver.info() !=
                Eigen::Success)
            {
                return false;
            }

            const Eigen::Matrix<double, 6, 1>
                total_eigenvalues =
                    total_solver.eigenvalues();

            const Eigen::Matrix<double, 6, 6>
                total_eigenvectors =
                    total_solver.eigenvectors();

            if (!total_eigenvalues.allFinite() ||
                !total_eigenvectors.allFinite())
            {
                return false;
            }

            const double total_lambda_max =
                total_eigenvalues(5);

            if (!std::isfinite(total_lambda_max) ||
                total_lambda_max <= 1.0e-12)
            {
                return false;
            }

            diagnostic.total_relative_eigenvalues =
                total_eigenvalues /
                total_lambda_max;

            if (total_eigenvalues(0) > 1.0e-12)
            {
                diagnostic.total_condition_number =
                    total_lambda_max /
                    total_eigenvalues(0);
            }

            const Eigen::Matrix<double, 6, 1>
                gradient_eigen =
                    total_eigenvectors.transpose() *
                    b_total_analysis;

            Eigen::Matrix<double, 6, 1>
                delta_eigen =
                    Eigen::Matrix<double, 6, 1>::Zero();

            const double damping =
                kLoopP2PlaneNumericalDampingRatio *
                std::max(
                    1.0,
                    total_lambda_max);

            diagnostic.suppressed_directions = 0;

            int usable_directions = 0;

            for (int i = 0;
                 i < 6;
                 ++i)
            {
                const double lambda =
                    total_eigenvalues(i);

                const double relative_lambda =
                    diagnostic.total_relative_eigenvalues(i);

                if (!std::isfinite(lambda) ||
                    lambda <= 1.0e-12 ||
                    !std::isfinite(relative_lambda))
                {
                    ++diagnostic.suppressed_directions;
                    continue;
                }

                double direction_scale = 1.0;

                if (config.enable_degeneracy_suppression)
                {
                    if (relative_lambda <
                        config.degeneracy_hard_relative_threshold)
                    {
                        ++diagnostic.suppressed_directions;
                        continue;
                    }

                    if (relative_lambda <
                        config.degeneracy_weak_relative_threshold)
                    {
                        direction_scale =
                            std::clamp(
                                relative_lambda /
                                    config.degeneracy_weak_relative_threshold,
                                0.0,
                                1.0);

                        ++diagnostic.suppressed_directions;
                    }
                }

                delta_eigen(i) =
                    direction_scale *
                    (-gradient_eigen(i) /
                     (lambda + damping));

                ++usable_directions;
            }

            if (usable_directions <= 0)
            {
                return false;
            }

            const Eigen::Matrix<double, 6, 1>
                delta_analysis =
                    total_eigenvectors *
                    delta_eigen;

            const Eigen::Matrix<double, 6, 1>
                delta =
                    diagnostic.parameter_unscale *
                    delta_analysis;

            if (!delta.allFinite())
            {
                return false;
            }

            const Eigen::Vector3d delta_rotation =
                delta.head<3>();

            const Eigen::Vector3d delta_translation =
                delta.tail<3>();

            const double delta_rotation_rad =
                delta_rotation.norm();

            const double delta_translation_norm =
                delta_translation.norm();



            Eigen::Matrix3d delta_R =
                Eigen::Matrix3d::Identity();

            if (delta_rotation_rad >
                1.0e-12)
            {
                delta_R =
                    Eigen::AngleAxisd(
                        delta_rotation_rad,
                        delta_rotation /
                            delta_rotation_rad)
                        .toRotationMatrix();
            }

            T_target_source.linear() =
                delta_R *
                T_target_source.rotation();

            T_target_source.translation() +=
                delta_translation;

            if (!T_target_source.matrix().allFinite())
            {
                return false;
            }

            ++iterations_completed;
            solved_at_least_once = true;
            output.iterations = iterations_completed;
            output.correspondences = diagnostic.correspondences;
            output.weak_directions = diagnostic.geometry_weak_directions;
            output.suppressed_directions = diagnostic.suppressed_directions;
            output.scale_L = diagnostic.scale_L;
            output.relative_eigenvalues = diagnostic.relative_eigenvalues;
            output.weakest_direction = diagnostic.weakest_direction_normalized;
            output.valid = true;


            const bool increment_converged =
                delta_translation_norm <=
                    increment_epsilon &&
                delta_rotation_rad <=
                    increment_epsilon;

            const bool fitness_converged =
                std::isfinite(previous_raw_rmse) &&
                std::isfinite(diagnostic.raw_rmse) &&
                std::abs(
                    previous_raw_rmse -
                    diagnostic.raw_rmse) <=
                    config.euclidean_fitness_epsilon;

            previous_raw_rmse =
                diagnostic.raw_rmse;

            if (increment_converged)
            {
                stopped_by_increment = true;
                break;
            }

            if (fitness_converged)
            {
                stopped_by_fitness = true;
                break;
            }
        }
        return solved_at_least_once &&
               T_target_source.matrix().allFinite();
    }

} // namespace

bool fr_tracking::SolvePlane(
    const Cloud::ConstPtr& source,
    const Cloud::ConstPtr& target,
    const pcl::search::KdTree<pcl::PointXYZI>::Ptr& tree,
    const Eigen::Isometry3d& seed,
    double correspondence_m,
    bool suppress_degeneracy,
    double hard_relative,
    double weak_relative,
    Eigen::Isometry3d& pose,
    PlaneDiagnostics& diagnostics)
{
    diagnostics = PlaneDiagnostics{};
    LoopVerifierConfig config;
    config.max_iterations = 25;
    config.max_correspondence_distance = correspondence_m;
    config.transformation_epsilon = 1.e-8;
    config.euclidean_fitness_epsilon = 1.e-5;
    config.point_to_plane_max_residual = correspondence_m;
    config.enable_degeneracy_suppression = suppress_degeneracy;
    config.degeneracy_hard_relative_threshold = hard_relative;
    config.degeneracy_weak_relative_threshold = weak_relative;
    // Isolate geometry suppression from loop-specific constraints.
    config.enable_ground_constraint = false;
    config.enable_weak_direction_seed_prior = false;
    PreparedSource src{source};
    PreparedTarget dst{target,tree};
    std::size_t iterations = 0;
    bool increment = false, fitness = false;
    const bool ok = RunPointToPlaneGaussNewtonV2(
        src,dst,seed,false,config,pose,iterations,increment,fitness,diagnostics);
    diagnostics.stopped_by_increment = increment;
    diagnostics.stopped_by_fitness = fitness;
    diagnostics.valid = diagnostics.valid && ok;
    return ok;
}
