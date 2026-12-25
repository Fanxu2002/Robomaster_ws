#include "fr_slam/loop/scan_context_shadow.hpp"

#include <algorithm>
#include <cmath>
#include <numeric>
#include <queue>

ScanContextShadowDetector::ScanContextShadowDetector(
    const ScanContextShadowConfig &config)
    : config_(config),
      scan_context_(config.scan_context)
{
    if (config_.min_keyframe_id_separation == 0)
    {
        config_.min_keyframe_id_separation = 1;
    }

    if (!std::isfinite(config_.min_time_separation_sec) ||
        config_.min_time_separation_sec < 0.0)
    {
        config_.min_time_separation_sec = 10.0;
    }

    if (!std::isfinite(config_.max_scan_context_distance) ||
        config_.max_scan_context_distance <= 0.0)
    {
        config_.max_scan_context_distance = 0.40;
    }

    if (!std::isfinite(config_.max_candidate_distance) ||
        config_.max_candidate_distance <= 0.0)
    {
        config_.max_candidate_distance = 5.0;
    }

    if (config_.max_candidates == 0)
    {
        config_.max_candidates = 10;
    }

    if (config_.ringkey_top_n < config_.max_candidates)
        config_.ringkey_top_n = config_.max_candidates;

    config_.scan_context =
        scan_context_.GetConfig();
}

const ScanContextShadowDetector::DescriptorEntry *
ScanContextShadowDetector::FindDescriptor(
    std::size_t keyframe_id) const
{
    for (const DescriptorEntry &entry : database_)
    {
        if (entry.keyframe_id == keyframe_id)
        {
            return &entry;
        }
    }

    return nullptr;
}

Eigen::VectorXf ScanContextShadowDetector::MakeRingKey(
    const ScanContextDescriptor &descriptor)
{
    if (!descriptor.valid || descriptor.matrix.rows() == 0 ||
        descriptor.matrix.cols() == 0)
        return Eigen::VectorXf();
    // Standard ring key: average across sectors for each radial ring.
    return descriptor.matrix.rowwise().mean();
}

int ScanContextShadowDetector::BuildKdTree(
    std::vector<std::size_t> &indices,
    std::size_t begin, std::size_t end,
    std::size_t depth) const
{
    if (begin >= end)
        return -1;
    const std::size_t dims =
        static_cast<std::size_t>(database_[indices[begin]].ring_key.size());
    if (dims == 0)
        return -1;
    const std::size_t axis = depth % dims;
    const std::size_t mid = begin + (end - begin) / 2;
    std::nth_element(indices.begin() + begin,
                     indices.begin() + mid,
                     indices.begin() + end,
                     [this, axis](std::size_t a, std::size_t b) {
                         const float x = database_[a].ring_key[axis];
                         const float y = database_[b].ring_key[axis];
                         return x < y || (x == y && a < b);
                     });
    const int node = static_cast<int>(kd_nodes_.size());
    kd_nodes_.push_back(KdNode{indices[mid], axis, -1, -1});
    const int left = BuildKdTree(indices, begin, mid, depth + 1);
    const int right = BuildKdTree(indices, mid + 1, end, depth + 1);
    kd_nodes_[node].left = left;
    kd_nodes_[node].right = right;
    return node;
}

void ScanContextShadowDetector::EnsureKdTree() const
{
    if (kd_indexed_count_ == database_.size())
        return;
    kd_nodes_.clear();
    kd_root_ = -1;
    std::vector<std::size_t> indices;
    indices.reserve(database_.size());
    for (std::size_t i = 0; i < database_.size(); ++i)
        if (database_[i].ring_key.size() > 0 &&
            database_[i].ring_key.allFinite())
            indices.push_back(i);
    kd_nodes_.reserve(indices.size());
    kd_root_ = BuildKdTree(indices, 0, indices.size(), 0);
    kd_indexed_count_ = database_.size();
}

void ScanContextShadowDetector::SearchKdTree(
    int node, const Eigen::VectorXf &query,
    std::size_t current_keyframe_id,
    double current_timestamp, std::size_t limit,
    std::priority_queue<std::pair<double, std::size_t>> &best) const
{
    if (node < 0)
        return;
    const KdNode &n = kd_nodes_[node];
    const DescriptorEntry &entry = database_[n.entry];
    const double delta =
        static_cast<double>(query[n.axis] - entry.ring_key[n.axis]);
    const int near_child = delta < 0.0 ? n.left : n.right;
    const int far_child = delta < 0.0 ? n.right : n.left;
    SearchKdTree(near_child, query, current_keyframe_id,
                 current_timestamp, limit, best);
    if (entry.keyframe_id < current_keyframe_id &&
        current_keyframe_id - entry.keyframe_id >=
            config_.min_keyframe_id_separation &&
        std::isfinite(current_timestamp - entry.timestamp) &&
        current_timestamp - entry.timestamp >=
            config_.min_time_separation_sec &&
        entry.ring_key.size() == query.size())
    {
        const double d2 = (query - entry.ring_key).squaredNorm();
        if (std::isfinite(d2))
        {
            const std::pair<double, std::size_t> item(d2, n.entry);
            if (best.size() < limit)
                best.push(item);
            else if (item < best.top())
            {
                best.pop();
                best.push(item);
            }
        }
    }
    if (best.size() < limit || delta * delta <= best.top().first)
        SearchKdTree(far_child, query, current_keyframe_id,
                     current_timestamp, limit, best);
}

bool ScanContextShadowDetector::AddKeyframe(
    const Keyframe &keyframe)
{
    if (!keyframe.cloud || keyframe.cloud->empty() ||
        !std::isfinite(keyframe.timestamp) ||
        !keyframe.T_WL.matrix().allFinite())
        return false;
    if (FindDescriptor(keyframe.id) != nullptr)
        return true;
    const ScanContextDescriptor descriptor =
        scan_context_.MakeDescriptor(keyframe.cloud);
    if (!descriptor.valid)
        return false;
    DescriptorEntry entry;
    entry.keyframe_id = keyframe.id;
    entry.timestamp = keyframe.timestamp;
    entry.T_WL = keyframe.T_WL;
    entry.ring_key = MakeRingKey(descriptor);
    entry.descriptor = descriptor;
    if (entry.ring_key.size() == 0 || !entry.ring_key.allFinite())
        return false;
    database_.push_back(std::move(entry));
    // KD-tree is lazily rebuilt at next query, once per database update.
    return true;
}

std::vector<ScanContextShadowCandidate>
ScanContextShadowDetector::Detect(
    std::size_t current_keyframe_id,
    ScanContextShadowDiagnostics *diagnostics) const
{
    std::vector<ScanContextShadowCandidate> candidates;
    if (diagnostics != nullptr)
    {
        *diagnostics = ScanContextShadowDiagnostics();
        diagnostics->database_entries = database_.size();
    }
    const DescriptorEntry *current = FindDescriptor(current_keyframe_id);
    if (!current || !current->descriptor.valid ||
        !current->T_WL.matrix().allFinite() ||
        current->ring_key.size() == 0)
        return candidates;

    // Keep temporal eligibility and the pose supplement independent of
    // the ring-key coarse search. Pose supplement is still at most one.
    std::vector<std::pair<double, std::size_t>> supplements;
    for (std::size_t i = 0; i < database_.size(); ++i)
    {
        const DescriptorEntry &history = database_[i];
        if (history.keyframe_id >= current_keyframe_id ||
            current_keyframe_id - history.keyframe_id <
                config_.min_keyframe_id_separation)
            continue;
        const double dt = current->timestamp - history.timestamp;
        if (!std::isfinite(dt) || dt < config_.min_time_separation_sec)
            continue;
        if (diagnostics)
            ++diagnostics->separation_eligible;
        if (!config_.enable_pose_supplement ||
            current_keyframe_id - history.keyframe_id <
                config_.pose_supplement_min_keyframe_id_separation)
            continue;
        const double pose_distance =
            (current->T_WL.translation() - history.T_WL.translation()).norm();
        if (std::isfinite(pose_distance) &&
            pose_distance <= config_.pose_supplement_max_distance)
            supplements.emplace_back(pose_distance, i);
    }

    EnsureKdTree();
    std::priority_queue<std::pair<double, std::size_t>> best;
    SearchKdTree(kd_root_, current->ring_key,
                 current_keyframe_id, current->timestamp,
                 config_.ringkey_top_n, best);
    std::vector<std::size_t> shortlist;
    shortlist.reserve(best.size());
    while (!best.empty())
    {
        shortlist.push_back(best.top().second);
        best.pop();
    }
    if (diagnostics)
        diagnostics->coarse_candidates = shortlist.size();

    auto compare_entry = [&](std::size_t index, bool is_supplement,
                             ScanContextShadowCandidate &candidate) -> bool {
        const DescriptorEntry &history = database_[index];
        const ScanContextMatch match =
            scan_context_.Compare(history.descriptor, current->descriptor);
        if (!match.valid || !std::isfinite(match.distance))
            return false;
        if (diagnostics)
            ++diagnostics->valid_matches;
        candidate.current_id = current_keyframe_id;
        candidate.candidate_id = history.keyframe_id;
        candidate.pose_distance =
            (current->T_WL.translation() - history.T_WL.translation()).norm();
        candidate.time_separation_sec = current->timestamp - history.timestamp;
        candidate.scan_context_distance = match.distance;
        candidate.scan_context_similarity = match.similarity;
        candidate.raw_cosine_similarity = match.raw_cosine_similarity;
        candidate.sector_coverage_ratio = match.sector_coverage_ratio;
        candidate.cell_coverage_ratio = match.cell_coverage_ratio;
        candidate.compared_sectors = match.compared_sectors;
        candidate.sector_shift = match.sector_shift;
        candidate.yaw_shift_deg = match.yaw_shift_deg;
        candidate.pose_supplement = is_supplement;
        if (diagnostics &&
            (!diagnostics->has_best_match ||
             candidate.scan_context_distance <
                 diagnostics->best_match.scan_context_distance))
        {
            diagnostics->has_best_match = true;
            diagnostics->best_match = candidate;
        }
        return true;
    };

    for (const std::size_t index : shortlist)
    {
        ScanContextShadowCandidate candidate;
        if (!compare_entry(index, false, candidate))
            continue;
        if (candidate.scan_context_distance > config_.max_scan_context_distance)
            continue;
        if (config_.use_pose_distance_gate &&
            (!std::isfinite(candidate.pose_distance) ||
             candidate.pose_distance > config_.max_candidate_distance))
            continue;
        candidates.push_back(candidate);
    }

    std::sort(candidates.begin(), candidates.end(),
              [](const ScanContextShadowCandidate &a,
                 const ScanContextShadowCandidate &b) {
                  if (a.scan_context_distance != b.scan_context_distance)
                      return a.scan_context_distance < b.scan_context_distance;
                  return a.pose_distance < b.pose_distance;
              });
    if (candidates.size() > config_.max_candidates)
        candidates.resize(config_.max_candidates);

    // Unlike ordinary Top-K, keep the pose-based rescue path available
    // even if the closest historical frame is not inside the KD shortlist.
    if (!supplements.empty())
    {
        std::sort(supplements.begin(), supplements.end());
        for (const auto &item : supplements)
        {
            const bool already_present = std::any_of(
                candidates.begin(), candidates.end(),
                [&](const ScanContextShadowCandidate &c) {
                    return c.candidate_id == database_[item.second].keyframe_id;
                });
            if (already_present)
                break;
            ScanContextShadowCandidate supplement;
            if (compare_entry(item.second, true, supplement))
            {
                candidates.push_back(supplement);
                break;
            }
        }
    }
    if (diagnostics)
        diagnostics->accepted_candidates = candidates.size();
    return candidates;
}

std::size_t ScanContextShadowDetector::DescriptorCount() const
{
    return database_.size();
}

void ScanContextShadowDetector::Clear()
{
    database_.clear();
    kd_nodes_.clear();
    kd_root_ = -1;
    kd_indexed_count_ = 0;
}
