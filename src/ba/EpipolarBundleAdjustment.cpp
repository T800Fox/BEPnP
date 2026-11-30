#include "bepnp/ba/EpipolarBundleAdjustment.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <unordered_map>

#include <Eigen/Geometry>
#include <unsupported/Eigen/LevenbergMarquardt>
#include <unsupported/Eigen/NumericalDiff>

namespace bepnp {
namespace {

using Eigen::Index;

Mat3 skew(const Vec3& s) {
  Mat3 S;
  S << 0.0, -s.z(), s.y(),
       s.z(), 0.0, -s.x(),
       -s.y(), s.x(), 0.0;
  return S;
}

Mat3 so3_exp(const Vec3& w) {
  const double angle = w.norm();
  if (angle < 1e-12) {
    return Mat3::Identity() + skew(w);
  }
  return Eigen::AngleAxisd(angle, w / angle).toRotationMatrix();
}

Vec3 so3_log(const Mat3& R) {
  const Eigen::AngleAxisd aa(R);
  return aa.angle() * aa.axis();
}

Mat4 rigid_inverse(const Mat4& T) {
  Mat4 inv = Mat4::Identity();
  const Mat3 Rt = T.topLeftCorner<3, 3>().transpose();
  inv.topLeftCorner<3, 3>() = Rt;
  inv.topRightCorner<3, 1>() = -Rt * T.topRightCorner<3, 1>();
  return inv;
}

/// Which relative transform a block of residuals uses. Names read
/// "<view a>_<view b>" with l = E(T)' x_a and the distance taken for x_b.
enum class Kind {
  Kf2L_Frame,  // T = inv(P_kf2) * P_f
  Kf2R_Frame,  // T = inv(T0) * inv(P_kf2) * P_f
  Kf2L_Kf1L,   // T = inv(P_kf2)
  Kf2L_Kf1R,   // T = inv(P_kf2) * T0
  Kf2R_Kf1L,   // T = inv(T0) * inv(P_kf2)
  Kf2R_Kf1R,   // T = inv(T0) * inv(P_kf2) * T0
  Frame_Frame, // T = inv(P_j) * P_i, x_a = frame j, x_b = frame i
  Frame_Kf1L,  // T = inv(P_f)
  Frame_Kf1R,  // T = inv(P_f) * T0
};

struct Term {
  Kind kind;
  std::size_t i = 0;  // frame index (Frame_Frame: the earlier frame)
  std::size_t j = 0;  // Frame_Frame: the later frame
  Matrix3Xd xa;
  Matrix3Xd xb;
};

/// A view's observations as normalised homogeneous points + id lookup.
struct View {
  Matrix3Xd pts;
  std::unordered_map<LandmarkId, Index> index;  // id -> first column
};

View make_view(const Matrix2Xd& pix, const std::vector<LandmarkId>& ids,
               const Calibration& calib,
               const std::vector<std::uint8_t>* outliers = nullptr) {
  View v;
  v.pts.resize(3, pix.cols());
  Index n = 0;
  for (Index c = 0; c < pix.cols(); ++c) {
    const auto uc = static_cast<std::size_t>(c);
    if (outliers != nullptr && (*outliers)[uc] != 0) {
      continue;
    }
    // emplace keeps the first occurrence, like MATLAB's intersect.
    if (v.index.emplace(ids[uc], n).second) {
      v.pts.col(n) = calib.normalize(pix(0, c), pix(1, c));
      ++n;
    }
  }
  v.pts.conservativeResize(3, n);
  return v;
}

/// Columns of the landmarks `a` and `b` share, in ascending id order
/// (MATLAB intersect order).
void common(const View& a, const View& b, Matrix3Xd& xa, Matrix3Xd& xb,
            const View* aPts = nullptr, const View* bPts = nullptr) {
  std::vector<std::pair<LandmarkId, std::pair<Index, Index>>> hits;
  for (const auto& [id, ca] : a.index) {
    const auto it = b.index.find(id);
    if (it != b.index.end()) {
      hits.push_back({id, {ca, it->second}});
    }
  }
  std::sort(hits.begin(), hits.end(),
            [](const auto& l, const auto& r) { return l.first < r.first; });
  const Matrix3Xd& pa = (aPts != nullptr ? aPts : &a)->pts;
  const Matrix3Xd& pb = (bPts != nullptr ? bPts : &b)->pts;
  xa.resize(3, static_cast<Index>(hits.size()));
  xb.resize(3, static_cast<Index>(hits.size()));
  for (std::size_t k = 0; k < hits.size(); ++k) {
    xa.col(static_cast<Index>(k)) = pa.col(hits[k].second.first);
    xb.col(static_cast<Index>(k)) = pb.col(hits[k].second.second);
  }
}

/// Least-squares functor for Eigen's Levenberg-Marquardt.
/// Parameters: [w_1 t_1 ... w_M t_M (w_0)], pose_k = [exp(w_k) t_k], and
/// w_0 the stereo rotation when it is optimised.
struct SegmentCost : Eigen::DenseFunctor<double> {
  SegmentCost(const std::vector<Term>* terms, std::size_t numPoses,
              Index numResiduals, bool withStereoRotation,
              const Mat3& fixedStereoR, const Vec3& stereoT, double delta)
      : Eigen::DenseFunctor<double>(
            static_cast<int>(6 * numPoses + (withStereoRotation ? 3 : 0)),
            static_cast<int>(numResiduals)),
        terms_(terms),
        numPoses_(numPoses),
        withStereoRotation_(withStereoRotation),
        fixedStereoR_(fixedStereoR),
        stereoT_(stereoT),
        delta_(delta) {}

  Mat4 pose(const InputType& x, std::size_t k) const {
    const Index o = static_cast<Index>(6 * k);
    Mat4 T = Mat4::Identity();
    T.topLeftCorner<3, 3>() = so3_exp(x.segment<3>(o));
    T.topRightCorner<3, 1>() = x.segment<3>(o + 3);
    return T;
  }

  Mat4 stereo(const InputType& x) const {
    Mat4 T0 = Mat4::Identity();
    T0.topLeftCorner<3, 3>() =
        withStereoRotation_ ? so3_exp(x.tail<3>()) : fixedStereoR_;
    T0.topRightCorner<3, 1>() = stereoT_;
    return T0;
  }

  int operator()(const InputType& x, ValueType& fvec) const {
    std::vector<Mat4, Eigen::aligned_allocator<Mat4>> P(numPoses_);
    std::vector<Mat4, Eigen::aligned_allocator<Mat4>> Pinv(numPoses_);
    for (std::size_t k = 0; k < numPoses_; ++k) {
      P[k] = pose(x, k);
      Pinv[k] = rigid_inverse(P[k]);
    }
    const Mat4 T0 = stereo(x);
    const Mat4 T0inv = rigid_inverse(T0);
    const Mat4& Pkf2inv = Pinv.back();

    Index row = 0;
    for (const Term& term : *terms_) {
      Mat4 T = Mat4::Identity();
      switch (term.kind) {
        case Kind::Kf2L_Frame: T = Pkf2inv * P[term.i]; break;
        case Kind::Kf2R_Frame: T = T0inv * Pkf2inv * P[term.i]; break;
        case Kind::Kf2L_Kf1L:  T = Pkf2inv; break;
        case Kind::Kf2L_Kf1R:  T = Pkf2inv * T0; break;
        case Kind::Kf2R_Kf1L:  T = T0inv * Pkf2inv; break;
        case Kind::Kf2R_Kf1R:  T = T0inv * Pkf2inv * T0; break;
        case Kind::Frame_Frame: T = Pinv[term.j] * P[term.i]; break;
        case Kind::Frame_Kf1L: T = Pinv[term.i]; break;
        case Kind::Frame_Kf1R: T = Pinv[term.i] * T0; break;
      }
      // E = [t]x R;  l = E' x_a;  d = (l . x_b) / ||l_12||
      const Mat3 Et = (skew(T.topRightCorner<3, 1>()) *
                       T.topLeftCorner<3, 3>()).transpose();
      for (Index c = 0; c < term.xa.cols(); ++c) {
        const Vec3 l = Et * term.xa.col(c);
        const double ln = std::hypot(l.x(), l.y());
        const double d = ln > 0.0 ? l.dot(term.xb.col(c)) / ln : 0.0;
        fvec(row++) = std::min(std::abs(d), delta_) / delta_;
      }
    }
    return 0;
  }

 private:
  const std::vector<Term>* terms_;
  std::size_t numPoses_;
  bool withStereoRotation_;
  Mat3 fixedStereoR_;
  Vec3 stereoT_;
  double delta_;
};

}  // namespace

EpipolarBundleAdjustment::EpipolarBundleAdjustment(const Calibration& calib,
                                                   EpipolarBAOptions options)
    : calib_(calib), options_(options) {
  if (!(options_.tlsDelta > 0.0)) {
    throw std::invalid_argument("EpipolarBAOptions::tlsDelta must be > 0");
  }
}

EpipolarBAResult EpipolarBundleAdjustment::refine(
    const StereoFrame& kf1, const StereoFrame& kf2,
    const std::vector<const Frame*>& frames, const PoseList& initPoses) const {
  const std::size_t M = initPoses.size();
  if (M != frames.size() + 1) {
    throw std::invalid_argument(
        "EpipolarBundleAdjustment::refine: expected " +
        std::to_string(frames.size() + 1) + " initial poses (frames + KF2), got " +
        std::to_string(M));
  }

  // ---- Observations, normalised, with id lookup -------------------------
  const View kf1L = make_view(kf1.leftPts, kf1.pointIds, calib_);
  const View kf1R = make_view(kf1.rightPts, kf1.pointIds, calib_);
  const View kf2L = make_view(kf2.leftPts, kf2.pointIds, calib_);
  const View kf2R = make_view(kf2.rightPts, kf2.pointIds, calib_);
  std::vector<View> fv;
  fv.reserve(frames.size());
  for (const Frame* f : frames) {
    fv.push_back(make_view(f->imagePts, f->pointIds, calib_,
                           options_.inliersOnly ? &f->outliers : nullptr));
  }

  // ---- Residual blocks (same groups and order as Epipolar_BA_Multi) -----
  std::vector<Term> terms;
  auto add = [&terms](Kind kind, std::size_t i, std::size_t j, const View& a,
                      const View& b, const View* aPts, const View* bPts) {
    Term t{kind, i, j, {}, {}};
    common(a, b, t.xa, t.xb, aPts, bPts);
    if (t.xa.cols() > 0) {
      terms.push_back(std::move(t));
    }
  };

  // 1.1 KF2 <-> regular frames
  for (std::size_t f = 0; f < fv.size(); ++f) {
    add(Kind::Kf2L_Frame, f, 0, kf2L, fv[f], nullptr, nullptr);
    add(Kind::Kf2R_Frame, f, 0, kf2L, fv[f], &kf2R, nullptr);
  }
  // 1.2 KF2 <-> KF1 (ids shared by the two keyframes)
  add(Kind::Kf2L_Kf1L, 0, 0, kf2L, kf1L, nullptr, nullptr);
  add(Kind::Kf2L_Kf1R, 0, 0, kf2L, kf1L, nullptr, &kf1R);
  add(Kind::Kf2R_Kf1L, 0, 0, kf2L, kf1L, &kf2R, nullptr);
  add(Kind::Kf2R_Kf1R, 0, 0, kf2L, kf1L, &kf2R, &kf1R);
  // 2 regular frame pairs
  for (std::size_t i = 0; i + 1 < fv.size(); ++i) {
    for (std::size_t j = i + 1; j < fv.size(); ++j) {
      add(Kind::Frame_Frame, i, j, fv[j], fv[i], nullptr, nullptr);
    }
  }
  // 3 regular frames <-> KF1
  for (std::size_t f = 0; f < fv.size(); ++f) {
    add(Kind::Frame_Kf1L, f, 0, fv[f], kf1L, nullptr, nullptr);
    add(Kind::Frame_Kf1R, f, 0, fv[f], kf1L, nullptr, &kf1R);
  }

  Index numResiduals = 0;
  for (const Term& t : terms) {
    numResiduals += t.xa.cols();
  }

  // ---- Parameters ---------------------------------------------------------
  const bool withR0 = options_.optimiseStereoRotation;
  const Index n = static_cast<Index>(6 * M + (withR0 ? 3 : 0));
  if (numResiduals < n) {
    throw std::invalid_argument(
        "EpipolarBundleAdjustment::refine: only " +
        std::to_string(numResiduals) + " residuals for " + std::to_string(n) +
        " parameters");
  }

  Eigen::VectorXd x(n);
  for (std::size_t k = 0; k < M; ++k) {
    const Index o = static_cast<Index>(6 * k);
    x.segment<3>(o) = so3_log(initPoses[k].topLeftCorner<3, 3>());
    x.segment<3>(o + 3) = initPoses[k].topRightCorner<3, 1>();
  }
  if (withR0) {
    x.tail<3>() = so3_log(calib_.R_l1_r1);
  }

  const SegmentCost cost(&terms, M, numResiduals, withR0, calib_.R_l1_r1,
                         calib_.t_l1_r1, options_.tlsDelta);

  EpipolarBAResult result;
  result.numResiduals = static_cast<std::size_t>(numResiduals);
  result.numParameters = static_cast<std::size_t>(n);
  {
    Eigen::VectorXd f(numResiduals);
    cost(x, f);
    result.initialCost = f.squaredNorm();
    result.initialInBand = static_cast<std::size_t>((f.array() < 1.0).count());
  }

  Eigen::NumericalDiff<SegmentCost> numDiff(cost);
  Eigen::LevenbergMarquardt<Eigen::NumericalDiff<SegmentCost>> lm(numDiff);
  lm.setXtol(options_.xtol);
  lm.setFtol(options_.ftol);
  lm.setMaxfev(options_.maxFunctionEvals);
  result.status = static_cast<int>(lm.minimize(x));
  result.iterations = static_cast<int>(lm.iterations());

  {
    Eigen::VectorXd f(numResiduals);
    cost(x, f);
    result.finalCost = f.squaredNorm();
    result.finalInBand = static_cast<std::size_t>((f.array() < 1.0).count());
  }

  result.poses.resize(M);
  for (std::size_t k = 0; k < M; ++k) {
    result.poses[k] = cost.pose(x, k);
    result.maxTranslationChange = std::max(
        result.maxTranslationChange,
        (result.poses[k].topRightCorner<3, 1>() -
         initPoses[k].topRightCorner<3, 1>()).norm());
  }
  result.R_l1_r1 = withR0 ? so3_exp(x.tail<3>()) : calib_.R_l1_r1;

  if (options_.maxTranslationChange > 0.0 &&
      result.maxTranslationChange > options_.maxTranslationChange) {
    result.accepted = false;
    result.poses = initPoses;
    result.R_l1_r1 = calib_.R_l1_r1;
  }
  return result;
}

}  // namespace bepnp
