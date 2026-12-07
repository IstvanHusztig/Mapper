#include "revisit_carry.h"

#include "revisit_fit.h"

#include <algorithm>
#include <cmath>

namespace
{
    constexpr double DEG = 180.0 / 3.141592653589793;

    std::string f(double v, const char *spec)
    {
        return revisit_py_format(v, spec);
    }

    bool inside(double t, const std::vector<std::pair<double, double>> &ranges)
    {
        for (const auto &[a, b] : ranges)
            if (t >= a && t < b)
                return true;
        return false;
    }

    Eigen::Matrix4d pose_of(const RevisitTrack &P, std::size_t k)
    {
        Eigen::Matrix4d M = Eigen::Matrix4d::Identity();
        M.block<3, 3>(0, 0) = P.R[k];
        M.block<3, 1>(0, 3) = P.p[k];
        return M;
    }

    // a sum in numpy's order over axis 0 of a C-ordered (n, 3) array: row after row
    Eigen::Vector3d mean_rows(const std::vector<Eigen::Vector3d> &v)
    {
        Eigen::Vector3d s = Eigen::Vector3d::Zero();
        for (const Eigen::Vector3d &x : v)
            s += x;
        return s / static_cast<double>(v.size());
    }
} // namespace

std::vector<std::size_t> revisit_corrected_nodes(const RevisitTrack &start, const RevisitKnots &knots, const std::vector<std::pair<double, double>> &ranges)
{
    std::vector<std::size_t> idx;
    for (std::size_t k = 0; k < start.t.size(); k++)
        if (inside(start.t[k], ranges) && knots.weights(start.t[k]).q0 >= 0)
            idx.push_back(k);
    return idx;
}

RevisitTrack revisit_carry_outside(const RevisitTrack &start, const RevisitTrack &fitted, const std::vector<std::size_t> &idx)
{
    RevisitTrack pose = fitted;
    if (idx.empty())
        return pose;
    std::vector<double> ti(idx.size());
    for (std::size_t i = 0; i < idx.size(); i++)
        ti[i] = start.t[idx[i]];
    std::size_t at = 0;
    for (std::size_t k = 0; k < start.t.size(); k++)
    {
        while (at < idx.size() && idx[at] < k)
            at++;
        if (at < idx.size() && idx[at] == k)
            continue;
        std::size_t j = 0;
        if (idx.size() > 1)
        {
            j = static_cast<std::size_t>(std::lower_bound(ti.begin(), ti.end(), start.t[k]) - ti.begin());
            j = std::clamp<std::size_t>(j, 1, idx.size() - 1);
            if (std::abs(ti[j - 1] - start.t[k]) <= std::abs(ti[j] - start.t[k]))
                j--;
        }
        const std::size_t e = idx[j];
        const Eigen::Matrix3d dR = pose.R[e] * start.R[e].transpose();
        pose.R[k] = dR * start.R[k];
        pose.p[k] = pose.p[e] + dR * (start.p[k] - start.p[e]);
    }
    return pose;
}

RevisitTrack revisit_carry_with_handle(const RevisitTrack &start, const RevisitTrack &fitted, const std::vector<std::size_t> &idx, double handle_s,
                                       const RevisitRule &rule, std::vector<RevisitPiece> &pieces, Logger &logger)
{
    RevisitTrack pose = fitted;
    if (idx.empty())
        return pose;
    const std::vector<double> &t = start.t;
    const std::size_t n = idx.size(), N = t.size();
    std::vector<Eigen::Vector3d> th(n), uu(n);
    for (std::size_t i = 0; i < n; i++)
    {
        th[i] = revisit_rot_log(fitted.R[idx[i]] * start.R[idx[i]].transpose()); // the correction per fitted node
        uu[i] = fitted.p[idx[i]] - start.p[idx[i]];
    }
    const double h = std::min(handle_s, 0.5 * (t[idx.back()] - t[idx.front()]));
    for (const bool before : {true, false})
    {
        std::vector<std::size_t> beyond;
        if (before)
            for (std::size_t k = 0; k < idx.front(); k++)
                beyond.push_back(k);
        else
            for (std::size_t k = idx.back() + 1; k < N; k++)
                beyond.push_back(k);
        if (beyond.empty())
            continue;
        const std::size_t end = before ? 0 : n - 1;
        std::vector<double> w(n);
        for (std::size_t i = 0; i < n; i++)
        {
            if (h > 0)
                w[i] = before ? 1.0 - (t[idx[i]] - t[idx.front()]) / h : 1.0 - (t[idx.back()] - t[idx[i]]) / h;
            else
                w[i] = i == end ? 1.0 : -1.0;
        }
        std::vector<std::size_t> hm; // positions in idx of the handle
        for (std::size_t i = 0; i < n; i++)
            if (w[i] >= 0.0)
                hm.push_back(i);
        std::vector<Eigen::Vector3d> thh;
        for (const std::size_t i : hm)
            thh.push_back(th[i]);
        const Eigen::Vector3d m = mean_rows(thh);
        const Eigen::Matrix3d Rm = revisit_rot_exp(m);
        std::vector<Eigen::Vector3d> sh;
        for (const std::size_t i : hm)
            sh.push_back(fitted.p[idx[i]] - Rm * start.p[idx[i]]);
        const Eigen::Vector3d s = mean_rows(sh);
        // the blend over the handle (w = 0 at its inner end: the fit's own correction; 1 at the end node: the motion)
        std::vector<std::size_t> rigid = beyond;
        std::vector<std::size_t> k_nodes;
        for (const std::size_t i : hm)
        {
            const std::size_t k = idx[i];
            k_nodes.push_back(k);
            const double wk = std::clamp(w[i], 0.0, 1.0);
            const Eigen::Vector3d tb = (1.0 - wk) * th[i] + wk * m;
            const Eigen::Vector3d ub = (1.0 - wk) * uu[i] + wk * (Rm * start.p[k] + s - start.p[k]);
            pose.R[k] = revisit_rot_exp(tb) * start.R[k];
            pose.p[k] = start.p[k] + ub;
            if (wk == 1.0)
                rigid.push_back(k);
        }
        for (const std::size_t k : rigid)
        {
            pose.R[k] = Rm * start.R[k];
            pose.p[k] = Rm * start.p[k] + s;
        }
        // the report (design D3)
        const std::size_t e = idx[end];
        const std::size_t first = before ? beyond.back() : beyond.front();
        double spread2 = 0.0;
        for (const Eigen::Vector3d &x : thh)
            spread2 += (x - m).squaredNorm();
        const double spread = std::sqrt(spread2 / static_cast<double>(thh.size()));
        double far = 0.0;
        for (const std::size_t k : beyond)
            far = std::max(far, (start.p[k] - start.p[e]).norm());
        const Eigen::Vector3d shift = pose.p[e] - start.p[e];
        const std::size_t a = before ? first : e, b = before ? e : first;
        const auto across = [&](const RevisitTrack &P) { return Eigen::Matrix4d(pose_of(P, a).inverse() * pose_of(P, b)); };
        const Eigen::Matrix4d D = across(start).inverse() * across(pose);
        std::vector<std::size_t> span = k_nodes;
        span.push_back(first);
        std::sort(span.begin(), span.end());
        double blend = 0.0;
        for (std::size_t i = 0; i + 1 < span.size(); i++)
        {
            const double dt = t[span[i + 1]] - t[span[i]];
            const Eigen::Vector3d rp = revisit_rot_log(pose.R[span[i]].transpose() * pose.R[span[i + 1]]) / dt;
            const Eigen::Vector3d rs = revisit_rot_log(start.R[span[i]].transpose() * start.R[span[i + 1]]) / dt;
            blend = std::max(blend, (rp - rs).norm());
        }
        RevisitPiece piece;
        piece.side = before ? "before" : "after";
        piece.t_end = t[e];
        piece.handle_t0 = t[*std::min_element(k_nodes.begin(), k_nodes.end())];
        piece.handle_t1 = t[*std::max_element(k_nodes.begin(), k_nodes.end())];
        piece.handle_nodes = static_cast<int>(k_nodes.size());
        piece.nodes = static_cast<int>(beyond.size());
        piece.t_far = before ? t[beyond.front()] : t[beyond.back()];
        piece.shift = shift;
        piece.turn_deg = m * DEG;
        piece.spread_deg = spread * DEG;
        piece.far_m = far;
        piece.lever_m = spread * far;
        piece.blend_rate_deg_s = span.size() > 1 ? blend * DEG : 0.0;
        const Eigen::Vector3d dr = revisit_rot_log(D.block<3, 3>(0, 0)) * DEG;
        piece.across = {D(0, 3), D(1, 3), D(2, 3), dr.x(), dr.y(), dr.z()};
        piece.warn_move = shift.norm() > rule.piece_move_warn_m;
        piece.warn_turn = piece.lever_m > rule.piece_turn_warn_m;
        std::string across_text;
        for (const double v : piece.across)
            across_text += " " + f(v, "+.2e");
        log_info(logger) << "  the walk " << piece.side << " the range (" << piece.nodes << " nodes to " << f(piece.t_far, ".1f") << " s) moved with the handle "
                         << f(piece.handle_t0, ".2f") << "-" << f(piece.handle_t1, ".2f") << " s: shift " << f(shift.x(), "+.3f") << " " << f(shift.y(), "+.3f") << " "
                         << f(shift.z(), "+.3f") << " m at " << f(t[e], ".2f") << " s, turn about the vertical " << f(piece.turn_deg.z(), "+.3f") << " deg, tilt "
                         << f(piece.turn_deg.x(), "+.3f") << " " << f(piece.turn_deg.y(), "+.3f") << " deg; the rotation's spread over the handle "
                         << f(piece.spread_deg, ".3f") << " deg, its lever to the farthest node (" << f(far, ".1f") << " m) " << f(piece.lever_m * 100, ".1f")
                         << " cm; the blend's largest rate against the start " << f(piece.blend_rate_deg_s, ".3f")
                         << " deg/s; the pose across the end against the start's" << across_text << " (m, deg)";
        if (piece.warn_move)
            log_warning(logger) << "  WARNING: the walk " << piece.side << " the range is shifted by " << f(shift.norm(), ".2f") << " m, beyond piece_move_warn_m "
                                << f(rule.piece_move_warn_m, "g") << " m (written)";
        if (piece.warn_turn)
            log_warning(logger) << "  WARNING: the walk " << piece.side << " the range is turned with a lever of " << f(piece.lever_m * 100, ".1f")
                                << " cm (the handle's rotation spread " << f(piece.spread_deg, ".3f") << " deg over " << f(far, ".1f")
                                << " m), beyond piece_turn_warn_m " << f(rule.piece_turn_warn_m, "g") << " m (written)";
        pieces.push_back(piece);
    }
    return pose;
}

RevisitTrack revisit_written_pose(const RevisitTrack &start, const RevisitTrack &fitted, const RevisitKnots &knots,
                                  const std::vector<std::pair<double, double>> &ranges, const RevisitRule &rule, std::vector<RevisitPiece> &pieces,
                                  Logger &logger, std::string &why)
{
    const std::vector<std::size_t> idx = revisit_corrected_nodes(start, knots, ranges);
    if (rule.end_handle_s <= 0)
        return revisit_carry_outside(start, fitted, idx);
    if (ranges.size() != 1)
    {
        why = "end_handle_s > 0 needs one range, not " + std::to_string(ranges.size());
        return start;
    }
    return revisit_carry_with_handle(start, fitted, idx, rule.end_handle_s, rule, pieces, logger);
}
