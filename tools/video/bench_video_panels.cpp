/* bench-video-panels: renders the two 3D panels of the per-sequence videos
 * (see make_video.py), one frame per camera image:
 *   lidar  the current LiDAR sweep colored by range, a recent map (past sweeps
 *          placed with the ground truth, voxel-decimated, gray by height), the
 *          ground-truth path (past solid, future dashed) and the vehicle, from
 *          a smooth chase camera.
 *   world  the simulated world as the cameras see it (the MVSim world XML),
 *          with the path and a simple model of the carrier, from an oblique
 *          overhead camera that follows the vehicle; optionally hiding what
 *          lies above the vehicle (roofs, ceilings, upper floors).
 * Rendering is off-screen with EGL: on a GPU or on Mesa llvmpipe.
 *
 * Usage: bench-video-panels --rawlog R.rawlog --gt GT.tum [options]
 * Run without arguments for the list of options.
 *
 * Output: frames at times t0 + k / fps (t0: first ground-truth stamp) within
 * [t-start, t-end]. With `--out -` (default), raw RGB24 frames on stdout: per
 * frame, the lidar panel and then the world panel (if any), each of
 * width x height pixels, rows top to bottom. With `--out DIR`, PNG files
 * DIR/lidar_NNNNNN.png and DIR/world_NNNNNN.png (NNNNNN: k).
 */
#include <mrpt/img/CImage.h>
#include <mrpt/img/color_maps.h>
#include <mrpt/io/CFileGZInputStream.h>
#include <mrpt/maps/CGenericPointsMap.h>
#include <mrpt/math/CQuaternion.h>
#include <mrpt/obs/CObservationPointCloud.h>
#include <mrpt/opengl/CFBORender.h>
#include <mrpt/poses/CPose3D.h>
#include <mrpt/serialization/CArchive.h>
#include <mrpt/system/CTicTac.h>
#include <mrpt/viz/CBox.h>
#include <mrpt/viz/CCylinder.h>
#include <mrpt/viz/CPointCloudColoured.h>
#include <mrpt/viz/CSetOfLines.h>
#include <mrpt/viz/CSetOfObjects.h>
#include <mrpt/viz/CSphere.h>
#include <mrpt/viz/Scene.h>
#include <mvsim/Block.h>
#include <mvsim/World.h>
#include <mvsim/WorldElements/WorldElementBase.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <map>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace
{
using mrpt::math::TPoint3D;
using mrpt::math::TPoint3Df;

// ---------------------------------------------------------------------------
// Command line: "--name value" pairs
// ---------------------------------------------------------------------------
const char* kUsage = R"(Usage: bench-video-panels --rawlog R.rawlog --gt GT.tum [options]
  --rawlog FILE      rawlog with the LiDAR sweeps (CObservationPointCloud)
  --gt FILE          vehicle (base_link) ground truth, TUM format
  --world FILE       MVSim world XML: adds the world panel
  --rig FILE         sensor rig XML for $env{MVSIM_LIO_RIG} in the world
  --platform NAME    carrier: car, car_highway, ugv, legged, dog, handheld (ugv)
  --width N          panel width [px] (1260)
  --height N         panel height [px] (1188)
  --scale X          point sizes and line widths factor (1, for 4K)
  --fps X            frame rate [Hz] (20)
  --t-start S        first frame time, from the first ground-truth stamp (0)
  --t-end S          last frame time, likewise (-1: end of the ground truth)
  --out -|DIR        raw RGB24 on stdout (-) or PNG files in DIR (-)
  --map-window S     age of the oldest sweep in the recent map [s] (30)
  --voxel M          voxel size of the recent map [m] (0: by carrier)
  --range-max M      range of the last sweep color [m] (0: from the first sweep)
  --cut-above M      cutaway: the world panel hides objects whose lowest point
                     is more than M above the ground under the vehicle, the
                     lidar panel the points above that height (0: none)
  --lidar-elevation D  chase camera elevation [deg] (24, 40 with a cutaway)
  --world-elevation D  follow camera elevation [deg] (50, 55 with a cutaway)
  --world-every N    render the world panel every N frames (1)
  --world-shadows B  world panel: shadows as in the world XML (1) or none (0)
)";

class Args
{
   public:
	Args(int argc, char** argv)
	{
		for (int i = 1; i < argc; i++)
		{
			const std::string a = argv[i];
			if (a.rfind("--", 0) != 0 || i + 1 >= argc)
			{
				throw std::runtime_error("Bad argument: " + a);
			}
			values_[a.substr(2)] = argv[++i];
		}
	}
	bool has(const std::string& k) const { return values_.count(k) != 0; }
	std::string str(const std::string& k, const std::string& def) const
	{
		const auto it = values_.find(k);
		return it == values_.end() ? def : it->second;
	}
	double num(const std::string& k, double def) const
	{
		const auto it = values_.find(k);
		return it == values_.end() ? def : std::stod(it->second);
	}

   private:
	std::map<std::string, std::string> values_;
};

// ---------------------------------------------------------------------------
// Ground truth
// ---------------------------------------------------------------------------
class Trajectory
{
   public:
	void load(const std::string& file)
	{
		std::ifstream f(file);
		if (!f)
		{
			throw std::runtime_error("Cannot read " + file);
		}
		std::string line;
		while (std::getline(f, line))
		{
			if (line.empty() || line[0] == '#')
			{
				continue;
			}
			std::istringstream ss(line);
			double t = 0;
			TPoint3D p;
			std::array<double, 4> q{};
			if (ss >> t >> p.x >> p.y >> p.z >> q[0] >> q[1] >> q[2] >> q[3])
			{
				t_.push_back(t);
				p_.push_back(p);
				q_.push_back(q);
			}
		}
		if (t_.size() < 2)
		{
			throw std::runtime_error("Too few poses in " + file);
		}
	}

	double tStart() const { return t_.front(); }
	double tEnd() const { return t_.back(); }

	mrpt::poses::CPose3D poseAt(double t) const
	{
		size_t i = 0;
		double a = 0;
		locate(t, i, a);
		const TPoint3D p = p_[i] + (p_[i + 1] - p_[i]) * a;
		const auto q = slerp(q_[i], q_[i + 1], a);
		return mrpt::poses::CPose3D(
			mrpt::math::CQuaternionDouble(q[3], q[0], q[1], q[2]), p.x, p.y, p.z);
	}

	TPoint3D positionAt(double t) const
	{
		size_t i = 0;
		double a = 0;
		locate(t, i, a);
		return p_[i] + (p_[i + 1] - p_[i]) * a;
	}

   private:
	/** Segment [i, i+1] and fraction a in [0, 1] of time t (clamped) */
	void locate(double t, size_t& i, double& a) const
	{
		if (t <= t_.front())
		{
			i = 0;
			a = 0;
			return;
		}
		if (t >= t_.back())
		{
			i = t_.size() - 2;
			a = 1;
			return;
		}
		const auto it = std::upper_bound(t_.begin(), t_.end(), t);
		i = static_cast<size_t>(it - t_.begin()) - 1;
		a = (t - t_[i]) / (t_[i + 1] - t_[i]);
	}

	static std::array<double, 4> slerp(
		const std::array<double, 4>& q0, std::array<double, 4> q1, double a)
	{
		double d = q0[0] * q1[0] + q0[1] * q1[1] + q0[2] * q1[2] + q0[3] * q1[3];
		if (d < 0)
		{
			for (auto& v : q1)
			{
				v = -v;
			}
			d = -d;
		}
		double w0 = 1 - a;
		double w1 = a;
		if (d < 0.9995)
		{
			const double th = std::acos(d);
			w0 = std::sin((1 - a) * th) / std::sin(th);
			w1 = std::sin(a * th) / std::sin(th);
		}
		std::array<double, 4> q{};
		double n = 0;
		for (int k = 0; k < 4; k++)
		{
			q[k] = w0 * q0[k] + w1 * q1[k];
			n += q[k] * q[k];
		}
		n = std::sqrt(n);
		for (auto& v : q)
		{
			v /= n;
		}
		return q;
	}

	std::vector<double> t_;
	std::vector<TPoint3D> p_;
	std::vector<std::array<double, 4>> q_;
};

/** Gaussian smoothing (sigma in samples), clamping at both ends */
std::vector<double> smooth(const std::vector<double>& x, double sigma)
{
	if (sigma < 0.5 || x.empty())
	{
		return x;
	}
	const int h = static_cast<int>(std::ceil(3 * sigma));
	std::vector<double> w(2 * h + 1);
	double sw = 0;
	for (int j = -h; j <= h; j++)
	{
		w[j + h] = std::exp(-0.5 * j * j / (sigma * sigma));
		sw += w[j + h];
	}
	const int n = static_cast<int>(x.size());
	std::vector<double> y(x.size());
	for (int i = 0; i < n; i++)
	{
		double s = 0;
		for (int j = -h; j <= h; j++)
		{
			s += w[j + h] * x[std::clamp(i + j, 0, n - 1)];
		}
		y[i] = s / sw;
	}
	return y;
}

// ---------------------------------------------------------------------------
// Carriers: model, base_link height and camera distances
// ---------------------------------------------------------------------------
struct Carrier
{
	double hBase = 0;  //!< base_link above the ground [m]
	double lidarDist = 9;  //!< chase camera distance at rest [m]
	double worldDist = 10;	//!< follow camera distance at rest [m]
	double voxel = 0.15;  //!< recent map voxel [m]
	double dash = 0.5;	//!< future path dash length [m]
	double length = 0.9;
	double width = 0.6;
	double height = 0.45;
	bool person = false;
};

Carrier carrierFor(const std::string& platform)
{
	Carrier c;
	if (platform.rfind("car", 0) == 0)
	{
		c.hBase = 1.15;
		c.lidarDist = 15;
		c.worldDist = 16;
		c.voxel = 0.3;
		c.dash = 1.5;
		c.length = 4.5;
		c.width = 1.8;
		c.height = 1.5;
	}
	else if (platform == "legged" || platform == "dog")
	{
		c.hBase = platform == "legged" ? 0.35 : 0.0;
		c.lidarDist = 7;
		c.worldDist = 8;
		c.length = 0.8;
		c.width = 0.35;
		c.height = 0.4;
	}
	else if (platform == "handheld")
	{
		c.hBase = 0.75;
		c.lidarDist = 7;
		c.worldDist = 8;
		c.person = true;
	}
	else if (platform != "ugv")
	{
		throw std::runtime_error("Unknown platform: " + platform);
	}
	return c;
}

/** The carrier model in base_link coordinates */
mrpt::viz::CSetOfObjects::Ptr makeModel(const Carrier& c, const mrpt::img::TColor& color)
{
	auto m = mrpt::viz::CSetOfObjects::Create();
	const double z0 = -c.hBase;
	if (c.person)
	{
		auto body = mrpt::viz::CCylinder::Create(0.2f, 0.17f, 1.45f, 24);
		body->setLocation(0, 0, z0);
		body->setColor_u8(color);
		auto head = mrpt::viz::CSphere::Create(0.13f, 20);
		head->setLocation(0, 0, z0 + 1.62);
		head->setColor_u8(color);
		m->insert(body);
		m->insert(head);
	}
	else
	{
		auto box = mrpt::viz::CBox::Create(
			TPoint3D(-0.5 * c.length, -0.5 * c.width, z0),
			TPoint3D(0.5 * c.length, 0.5 * c.width, z0 + c.height));
		box->setColor_u8(color);
		m->insert(box);
	}
	return m;
}

// ---------------------------------------------------------------------------
// LiDAR data
// ---------------------------------------------------------------------------
struct Sweep
{
	double stamp = 0;
	mrpt::poses::CPose3D sensorPose;
	std::vector<TPoint3Df> local;  //!< sensor frame, at each firing time
	std::vector<float> t;  //!< firing time from the stamp [s]
	std::vector<TPoint3Df> world;  //!< placed with the ground truth
	std::vector<float> range;
};

class SweepReader
{
   public:
	explicit SweepReader(const std::string& file)
		: in_(file), arch_(mrpt::serialization::archiveUniquePtrFrom(in_))
	{
	}

	/** Reads the next sweep, false at the end of the file */
	bool next(Sweep& s)
	{
		for (;;)
		{
			mrpt::serialization::CSerializable::Ptr obj;
			try
			{
				*arch_ >> obj;
			}
			catch (const mrpt::serialization::CExceptionEOF&)
			{
				return false;
			}
			catch (const std::exception& e)
			{
				// A truncated file: keep what was read.
				std::fprintf(stderr, "[bench-video-panels] Rawlog read stopped: %s\n", e.what());
				return false;
			}
			if (!obj)
			{
				return false;
			}
			const auto o = std::dynamic_pointer_cast<mrpt::obs::CObservationPointCloud>(obj);
			if (!o)
			{
				continue;
			}
			const auto pc = std::dynamic_pointer_cast<mrpt::maps::CGenericPointsMap>(o->pointcloud);
			if (!pc)
			{
				continue;
			}
			s.stamp = mrpt::Clock::toDouble(o->timestamp);
			s.sensorPose = o->sensorPose;
			const auto& xs = pc->getPointsBufferRef_x();
			const auto& ys = pc->getPointsBufferRef_y();
			const auto& zs = pc->getPointsBufferRef_z();
			const auto* ts = pc->getPointsBufferRef_float_field("t");
			const size_t n = xs.size();
			s.local.resize(n);
			s.t.resize(n);
			for (size_t i = 0; i < n; i++)
			{
				s.local[i] = {xs[i], ys[i], zs[i]};
				s.t[i] = ts ? (*ts)[i] : 0.0f;
			}
			return true;
		}
	}

   private:
	mrpt::io::CFileGZInputStream in_;
	mrpt::serialization::CArchive::UniquePtr arch_;
};

/** Places the points of a sweep in the world, each with the ground-truth pose
 * at its firing time (poses in bins of the sweep duration). */
void placeSweep(Sweep& s, const Trajectory& gt)
{
	constexpr int kBins = 32;
	float dur = 0;
	for (const float t : s.t)
	{
		dur = std::max(dur, t);
	}
	dur = std::max(dur, 1e-3f);
	std::array<std::array<float, 12>, kBins> tf{};
	for (int b = 0; b < kBins; b++)
	{
		const double tb = s.stamp + (b + 0.5) * dur / kBins;
		const auto p = gt.poseAt(tb) + s.sensorPose;
		const auto R = p.getRotationMatrix();
		for (int r = 0; r < 3; r++)
		{
			for (int c = 0; c < 3; c++)
			{
				tf[b][r * 3 + c] = static_cast<float>(R(r, c));
			}
		}
		tf[b][9] = static_cast<float>(p.x());
		tf[b][10] = static_cast<float>(p.y());
		tf[b][11] = static_cast<float>(p.z());
	}
	const size_t n = s.local.size();
	s.world.resize(n);
	s.range.resize(n);
	for (size_t i = 0; i < n; i++)
	{
		const int b = std::clamp(static_cast<int>(s.t[i] / dur * kBins), 0, kBins - 1);
		const auto& m = tf[b];
		const auto& q = s.local[i];
		s.world[i] = {
			m[0] * q.x + m[1] * q.y + m[2] * q.z + m[9],
			m[3] * q.x + m[4] * q.y + m[5] * q.z + m[10],
			m[6] * q.x + m[7] * q.y + m[8] * q.z + m[11]};
		s.range[i] = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z);
	}
}

/** Recent map: one point per voxel (the first one seen), dropped once no
 * sweep has seen its voxel for a while. */
class VoxelMap
{
   public:
	explicit VoxelMap(double voxel) : inv_(1.0 / voxel) {}

	void insert(const std::vector<TPoint3Df>& pts, double stamp)
	{
		for (const auto& p : pts)
		{
			const auto [it, isNew] = index_.try_emplace(key(p), static_cast<uint32_t>(pts_.size()));
			if (isNew)
			{
				pts_.push_back(p);
				seen_.push_back(stamp);
			}
			else
			{
				seen_[it->second] = stamp;
			}
		}
	}

	void expire(double tMin)
	{
		size_t j = 0;
		for (size_t i = 0; i < pts_.size(); i++)
		{
			if (seen_[i] >= tMin)
			{
				pts_[j] = pts_[i];
				seen_[j] = seen_[i];
				j++;
			}
		}
		if (j == pts_.size())
		{
			return;
		}
		pts_.resize(j);
		seen_.resize(j);
		index_.clear();
		for (size_t i = 0; i < j; i++)
		{
			index_.emplace(key(pts_[i]), static_cast<uint32_t>(i));
		}
	}

	const std::vector<TPoint3Df>& points() const { return pts_; }

   private:
	uint64_t key(const TPoint3Df& p) const
	{
		const auto cell = [this](float v)
		{
			return static_cast<uint64_t>(
					   static_cast<int64_t>(std::floor(v * inv_)) + (int64_t(1) << 20)) &
				   0x1fffff;
		};
		return cell(p.x) | (cell(p.y) << 21) | (cell(p.z) << 42);
	}

	double inv_;
	std::unordered_map<uint64_t, uint32_t> index_;
	std::vector<TPoint3Df> pts_;
	std::vector<double> seen_;
};

/** A colored point cloud whose points are replaced all at once */
class BulkPointCloud : public mrpt::viz::CPointCloudColoured
{
   public:
	void assign(std::vector<TPoint3Df>& pts, std::vector<mrpt::img::TColor>& colors)
	{
		{
			std::unique_lock<std::shared_mutex> lck(m_pointsMtx.data);
			m_vertex_buffer_data.swap(pts);
			m_color_buffer_data.swap(colors);
		}
		markAllPointsAsNew();
	}
};

// ---------------------------------------------------------------------------
// Camera paths and the drawn ground-truth path
// ---------------------------------------------------------------------------
/** Smoothed camera targets on the frame grid */
struct CameraTrack
{
	std::vector<TPoint3D> target;  //!< smoothed position on the ground
	std::vector<double> yaw;  //!< smoothed heading [rad]
	std::vector<double> speed;	//!< smoothed speed [m/s]
};

CameraTrack makeCameraTrack(const Trajectory& gt, const Carrier& car, double fps, size_t nFrames)
{
	std::vector<double> x(nFrames);
	std::vector<double> y(nFrames);
	std::vector<double> z(nFrames);
	std::vector<double> yaw(nFrames);
	std::vector<double> v(nFrames);
	const double t0 = gt.tStart();
	for (size_t k = 0; k < nFrames; k++)
	{
		const double t = t0 + k / fps;
		const auto p = gt.poseAt(t);
		x[k] = p.x();
		y[k] = p.y();
		z[k] = p.z() - car.hBase;
		yaw[k] = p.yaw();
		if (k > 0)
		{
			// Unwrapped, so that it can be filtered:
			yaw[k] = yaw[k - 1] + mrpt::math::wrapToPi(yaw[k] - yaw[k - 1]);
		}
		const double dt = 0.25;
		v[k] = (gt.positionAt(t + dt) - gt.positionAt(t - dt)).norm() / (2 * dt);
	}
	CameraTrack c;
	x = smooth(x, 0.5 * fps);
	y = smooth(y, 0.5 * fps);
	z = smooth(z, 0.5 * fps);
	c.yaw = smooth(yaw, 1.0 * fps);
	c.speed = smooth(v, 3.0 * fps);
	for (size_t k = 0; k < nFrames; k++)
	{
		c.target.emplace_back(x[k], y[k], z[k]);
	}
	return c;
}

/** The path drawn in the panels: samples every few cm of travel, on the ground */
struct DrawnPath
{
	std::vector<double> t;
	std::vector<TPoint3D> p;
	std::vector<double> s;	//!< arc length [m]
};

DrawnPath makeDrawnPath(const Trajectory& gt, const Carrier& car)
{
	constexpr double kStep = 0.15;	// [m]
	constexpr double kDt = 0.02;  // [s]
	constexpr double kLift = 0.08;	// above the ground [m]
	DrawnPath d;
	const auto onGround = [&](double t)
	{
		auto p = gt.positionAt(t);
		p.z += kLift - car.hBase;
		return p;
	};
	d.t.push_back(gt.tStart());
	d.p.push_back(onGround(gt.tStart()));
	d.s.push_back(0);
	for (double t = gt.tStart() + kDt; t < gt.tEnd() + kDt; t += kDt)
	{
		const double tc = std::min(t, gt.tEnd());
		const auto p = onGround(tc);
		const double ds = (p - d.p.back()).norm();
		if (ds >= kStep || tc == gt.tEnd())
		{
			d.t.push_back(tc);
			d.p.push_back(p);
			d.s.push_back(d.s.back() + ds);
		}
	}
	return d;
}

/** Past (solid) and future (solid or dashed) parts of the path at time t */
void updatePathLines(
	const DrawnPath& path, const Trajectory& gt, const Carrier& car, double t,
	const TPoint3D& offset, double dash, mrpt::viz::CSetOfLines& past,
	mrpt::viz::CSetOfLines& future)
{
	past.clear();
	future.clear();
	auto cur = gt.positionAt(t);
	cur.z += 0.08 - car.hBase;
	const size_t iNext =
		static_cast<size_t>(std::upper_bound(path.t.begin(), path.t.end(), t) - path.t.begin());
	// Past:
	for (size_t i = 1; i < iNext; i++)
	{
		past.appendLine(path.p[i - 1] + offset, path.p[i] + offset);
	}
	if (iNext > 0 && iNext < path.p.size())
	{
		past.appendLine(path.p[iNext - 1] + offset, cur + offset);
	}
	// Future, from the current position; dashes fixed along the path:
	TPoint3D a = cur;
	double sa = iNext > 0 && iNext < path.p.size()
					? path.s[iNext - 1] + (cur - path.p[iNext - 1]).norm()
					: (iNext == 0 ? 0.0 : path.s.back());
	for (size_t i = iNext; i < path.p.size(); i++)
	{
		const TPoint3D& b = path.p[i];
		const double sb = path.s[i];
		if (dash <= 0)
		{
			future.appendLine(a + offset, b + offset);
		}
		else
		{
			// Split [a, b] at the dash boundaries (period 2 * dash):
			double s = sa;
			while (s < sb - 1e-9)
			{
				const double period = std::floor(s / (2 * dash));
				const bool on = std::fmod(s, 2 * dash) < dash;
				const double sEnd = std::min(sb, (period + (on ? 0.5 : 1.0)) * 2 * dash);
				if (on)
				{
					const double u0 = (s - sa) / std::max(1e-9, sb - sa);
					const double u1 = (sEnd - sa) / std::max(1e-9, sb - sa);
					future.appendLine(a + (b - a) * u0 + offset, a + (b - a) * u1 + offset);
				}
				s = sEnd;
			}
		}
		a = b;
		sa = sb;
	}
}

void setOrbitCamera(
	mrpt::viz::CCamera& cam, const TPoint3D& at, double azimuthDeg, double elevationDeg,
	double distance, double fovDeg)
{
	cam.set6DOFMode(false);
	cam.setProjectiveModel(true);
	cam.setProjectiveFOVdeg(static_cast<float>(fovDeg));
	cam.setPointingAt(at);
	cam.setAzimuthDegrees(static_cast<float>(azimuthDeg));
	cam.setElevationDegrees(static_cast<float>(elevationDeg));
	cam.setZoomDistance(static_cast<float>(distance));
}

// ---------------------------------------------------------------------------
// Output
// ---------------------------------------------------------------------------
/** Frames go to the original stdout; everything else printed to stdout (e.g.
 * library logs) is sent to stderr, so that it cannot corrupt the frames. */
std::FILE* takeStdoutForFrames()
{
	const int fd = dup(STDOUT_FILENO);
	if (fd < 0 || dup2(STDERR_FILENO, STDOUT_FILENO) < 0)
	{
		throw std::runtime_error("Cannot redirect stdout");
	}
	std::FILE* f = fdopen(fd, "wb");
	if (!f)
	{
		throw std::runtime_error("Cannot open the frames stream");
	}
	return f;
}

void writeRaw(const mrpt::img::CImage& img, std::FILE* f)
{
	const size_t w = img.getWidth();
	const size_t h = img.getHeight();
	if (!img.isColor())
	{
		throw std::runtime_error("Expected an RGB image");
	}
	for (size_t r = 0; r < h; r++)
	{
		const auto* row = img.ptrLine<uint8_t>(static_cast<int32_t>(r));
		if (std::fwrite(row, 1, 3 * w, f) != 3 * w)
		{
			throw std::runtime_error("Error writing the frames");
		}
	}
}

void savePng(const mrpt::img::CImage& img, const std::string& file)
{
	if (!img.saveToFile(file))
	{
		throw std::runtime_error("Cannot write " + file);
	}
}

std::string frameFile(const std::string& dir, const char* panel, size_t k)
{
	char name[64];
	std::snprintf(name, sizeof(name), "/%s_%06zu.png", panel, k);
	return dir + name;
}

const mrpt::img::TColorf kBackground(16 / 255.f, 18 / 255.f, 22 / 255.f);

}  // namespace

int main(int argc, char** argv)
{
	if (argc < 2)
	{
		std::fputs(kUsage, stderr);
		return 2;
	}
	try
	{
		const Args args(argc, argv);
		if (!args.has("rawlog") || !args.has("gt"))
		{
			std::fputs(kUsage, stderr);
			return 2;
		}
		const Carrier car = carrierFor(args.str("platform", "ugv"));
		const auto width = static_cast<unsigned>(args.num("width", 1260));
		const auto height = static_cast<unsigned>(args.num("height", 1188));
		const double scale = args.num("scale", 1.0);
		const double fps = args.num("fps", 20);
		const std::string out = args.str("out", "-");
		const bool toStdout = out == "-";
		std::FILE* frames = toStdout ? takeStdoutForFrames() : nullptr;
		const double mapWindow = args.num("map-window", 30);
		const double voxel = args.num("voxel", 0) > 0 ? args.num("voxel", 0) : car.voxel;
		double rangeMax = args.num("range-max", 0);
		const double cutAbove = args.num("cut-above", 0);
		// Higher views over the walls of indoor worlds:
		const double lidarElevation = args.num("lidar-elevation", cutAbove > 0 ? 40 : 24);
		const double worldElevation = args.num("world-elevation", cutAbove > 0 ? 55 : 50);
		const int worldEvery = std::max(1, static_cast<int>(args.num("world-every", 1)));
		const bool withWorld = args.has("world");

		Trajectory gt;
		gt.load(args.str("gt", ""));
		const double t0 = gt.tStart();
		const auto nAll = static_cast<size_t>(std::floor((gt.tEnd() - t0) * fps + 1e-6)) + 1;
		const double tEndRel = args.num("t-end", -1);
		const auto kFirst = static_cast<size_t>(std::ceil(args.num("t-start", 0) * fps - 1e-6));
		const size_t kLast =
			tEndRel < 0 ? nAll - 1
						: std::min(nAll - 1, static_cast<size_t>(std::floor(tEndRel * fps + 1e-6)));
		if (kFirst > kLast)
		{
			throw std::runtime_error("Empty time window");
		}

		const CameraTrack track = makeCameraTrack(gt, car, fps, nAll);
		const DrawnPath path = makeDrawnPath(gt, car);

		// The world panel first: its renderer owns the OpenGL context, and
		// renderers are released in reverse order.
		std::unique_ptr<mvsim::World> world;
		mrpt::viz::Scene worldVisual;
		mrpt::viz::Scene worldScene;
		std::vector<std::pair<mrpt::viz::CVisualObject::Ptr, double>> worldObjects;
		TPoint3D offset(0, 0, 0);
		std::unique_ptr<mrpt::opengl::CFBORender> worldRenderer;
		std::unique_ptr<mrpt::opengl::CFBORender> lidarRenderer;
		mrpt::opengl::CFBORender::Parameters rp(width, height);
		if (withWorld)
		{
			if (args.has("rig"))
			{
				// Includes are relative to the world file: an absolute path.
				const auto rig = std::filesystem::absolute(args.str("rig", ""));
				setenv("MVSIM_LIO_RIG", rig.string().c_str(), 1);
			}
			world = std::make_unique<mvsim::World>();
			world->headless(true);
			world->load_from_XML_file(args.str("world", ""));
			for (const auto& e : world->getListOfWorldElements())
			{
				e->guiUpdate(worldVisual, worldScene);
			}
			for (const auto& nb : world->getListOfBlocks())
			{
				nb.second->guiUpdate(worldVisual, worldScene);
			}
			auto vp = worldScene.getViewport();
			world->applyLightOptionsTo(*vp);
			vp->lightParameters().shadow_cascades =
				static_cast<uint8_t>(world->sensor_shadow_cascades());
			if (args.num("world-shadows", 1) == 0)
			{
				vp->enableShadowCasting(false);
			}
			vp->setViewportClipDistances(0.2f, 3000.0f);
			const auto ro = world->worldRenderOffset();
			offset = TPoint3D(ro.x, ro.y, ro.z);
			for (const auto& o : *vp)
			{
				if (o)
				{
					worldObjects.emplace_back(o, o->getBoundingBox().min.z);
				}
			}
			worldRenderer = std::make_unique<mrpt::opengl::CFBORender>(rp);
			rp.create_EGL_context = false;
		}
		lidarRenderer = std::make_unique<mrpt::opengl::CFBORender>(rp);

		// World panel overlays:
		auto worldPast = mrpt::viz::CSetOfLines::Create();
		auto worldFuture = mrpt::viz::CSetOfLines::Create();
		auto worldModel = makeModel(car, mrpt::img::TColor(255, 32, 80));
		worldPast->setColor_u8(mrpt::img::TColor(255, 255, 255));
		worldPast->setLineWidth(static_cast<float>(6 * scale));
		worldPast->enableAntiAliasing(true);
		worldFuture->setColor_u8(mrpt::img::TColor(150, 160, 178));
		worldFuture->setLineWidth(static_cast<float>(3 * scale));
		worldFuture->enableAntiAliasing(true);
		worldPast->castShadows(false);
		worldFuture->castShadows(false);
		if (withWorld)
		{
			worldScene.insert(worldPast);
			worldScene.insert(worldFuture);
			worldScene.insert(worldModel);
		}

		// LiDAR panel:
		mrpt::viz::Scene lidarScene;
		auto lvp = lidarScene.getViewport();
		lvp->setCustomBackgroundColor(kBackground);
		lvp->setViewportClipDistances(0.2f, 1000.0f);
		auto mapCloud = std::make_shared<BulkPointCloud>();
		mapCloud->setPointSize(static_cast<float>(1.0 * scale));
		mapCloud->enableVariablePointSize(true);
		mapCloud->setVariablePointSize_k(static_cast<float>(1.2 * scale));
		mapCloud->setVariablePointSize_DepthScale(0.25f);
		auto sweepCloud = std::make_shared<BulkPointCloud>();
		sweepCloud->setPointSize(static_cast<float>(2.0 * scale));
		sweepCloud->enableVariablePointSize(true);
		sweepCloud->setVariablePointSize_k(static_cast<float>(2.0 * scale));
		sweepCloud->setVariablePointSize_DepthScale(0.25f);
		auto lidarPast = mrpt::viz::CSetOfLines::Create();
		auto lidarFuture = mrpt::viz::CSetOfLines::Create();
		lidarPast->setColor_u8(mrpt::img::TColor(255, 255, 255));
		lidarPast->setLineWidth(static_cast<float>(5 * scale));
		lidarPast->enableAntiAliasing(true);
		lidarFuture->setColor_u8(mrpt::img::TColor(120, 128, 140));
		lidarFuture->setLineWidth(static_cast<float>(3 * scale));
		lidarFuture->enableAntiAliasing(true);
		auto lidarModel = makeModel(car, mrpt::img::TColor(255, 77, 109));
		lidarScene.insert(mapCloud);
		lidarScene.insert(sweepCloud);
		lidarScene.insert(lidarPast);
		lidarScene.insert(lidarFuture);
		lidarScene.insert(lidarModel);

		std::array<mrpt::img::TColor, 256> turbo;
		for (int i = 0; i < 256; i++)
		{
			// Skip the darkest blues, hard to see on the dark background:
			const float x = 0.08f + 0.92f * static_cast<float>(i) / 255.0f;
			turbo[i] = mrpt::img::colormap(mrpt::img::cmTURBO, x).asTColor();
		}

		// Streaming over the rawlog: the sweep shown at time t is the last
		// one completed by then; older ones go into the recent map.
		SweepReader reader(args.str("rawlog", ""));
		VoxelMap map(voxel);
		Sweep pending;
		Sweep current;
		bool havePending = reader.next(pending);
		bool haveCurrent = false;
		bool mapChanged = false;
		bool sweepChanged = false;
		double lastExpire = -1e9;
		const double tFirst = t0 + kFirst / fps;
		constexpr double kSweepPeriod = 0.1;

		mrpt::img::CImage lidarImg;
		mrpt::img::CImage worldImg;
		std::vector<TPoint3Df> bufPts;
		std::vector<mrpt::img::TColor> bufCols;
		double tLidar = 0;
		double tWorld = 0;
		double tData = 0;
		size_t nWorld = 0;
		mrpt::system::CTicTac tic;

		for (size_t k = kFirst; k <= kLast; k++)
		{
			const double t = t0 + k / fps;
			tic.Tic();
			while (havePending && pending.stamp + kSweepPeriod <= t + 1e-6)
			{
				if (haveCurrent && current.stamp + mapWindow >= tFirst)
				{
					map.insert(current.world, current.stamp);
					mapChanged = true;
				}
				std::swap(current, pending);
				haveCurrent = true;
				sweepChanged = true;
				if (current.stamp + mapWindow + kSweepPeriod >= tFirst)
				{
					placeSweep(current, gt);
				}
				else
				{
					current.world.clear();
					current.range.clear();
				}
				havePending = reader.next(pending);
				if (rangeMax <= 0 && current.range.size() > 100)
				{
					// Color scale from the first sweep: 90th percentile, 5 m steps.
					auto r = current.range;
					std::nth_element(r.begin(), r.begin() + r.size() * 9 / 10, r.end());
					rangeMax = std::clamp(5.0 * std::ceil(r[r.size() * 9 / 10] / 5.0), 10.0, 60.0);
				}
			}
			if (t - lastExpire >= 1.0)
			{
				map.expire(t - mapWindow);
				lastExpire = t;
				mapChanged = true;
			}

			// Recent map, gray by height above the ground under the vehicle,
			// and the last sweep by range; both without what lies above the
			// cutaway height, if any:
			const auto pose = gt.poseAt(t);
			const double ground = pose.z() - car.hBase;
			const float zCut = cutAbove > 0 ? static_cast<float>(ground + cutAbove) : 1e30f;
			if (mapChanged)
			{
				bufPts.clear();
				bufCols.clear();
				for (const auto& p : map.points())
				{
					if (p.z > zCut)
					{
						continue;
					}
					const double h = std::clamp((p.z - ground + 0.5) / 6.0, 0.0, 1.0);
					const double g = 55 + 125 * h;
					bufPts.push_back(p);
					bufCols.emplace_back(
						static_cast<uint8_t>(0.86 * g), static_cast<uint8_t>(0.93 * g),
						static_cast<uint8_t>(std::min(255.0, 1.06 * g)));
				}
				mapCloud->assign(bufPts, bufCols);
				mapChanged = false;
			}
			if (sweepChanged)
			{
				bufPts.clear();
				bufCols.clear();
				for (size_t i = 0; i < current.world.size(); i++)
				{
					if (current.world[i].z > zCut)
					{
						continue;
					}
					const int c =
						std::clamp(static_cast<int>(current.range[i] / rangeMax * 255.0), 0, 255);
					bufPts.push_back(current.world[i]);
					bufCols.push_back(turbo[c]);
				}
				sweepCloud->assign(bufPts, bufCols);
				sweepChanged = false;
			}

			updatePathLines(
				path, gt, car, t, TPoint3D(0, 0, 0), car.dash, *lidarPast, *lidarFuture);
			lidarModel->setPose(pose);
			tData += tic.Tac();

			// Chase camera: behind and above, yaw and distance smoothed:
			const double yawDeg = mrpt::RAD2DEG(track.yaw[k]);
			const double dLidar = car.lidarDist + 1.6 * track.speed[k];
			const TPoint3D ahead(std::cos(track.yaw[k]), std::sin(track.yaw[k]), 0);
			{
				mrpt::viz::CCamera cam;
				setOrbitCamera(
					cam, track.target[k] + ahead * (0.3 * dLidar), yawDeg + 180 - 15,
					lidarElevation, dLidar, 60);
				lidarRenderer->setCamera(cam);
			}
			tic.Tic();
			lidarRenderer->render_RGB(lidarScene, lidarImg);
			tLidar += tic.Tac();

			if (withWorld && (k - kFirst) % worldEvery == 0)
			{
				tic.Tic();
				updatePathLines(path, gt, car, t, offset, 0, *worldPast, *worldFuture);
				auto wp = pose;
				wp.x(wp.x() + offset.x);
				wp.y(wp.y() + offset.y);
				wp.z(wp.z() + offset.z);
				worldModel->setPose(wp);
				if (cutAbove > 0)
				{
					const double zCut = ground + offset.z + cutAbove;
					for (auto& [obj, zmin] : worldObjects)
					{
						const bool visible = zmin < zCut;
						if (obj->isVisible() != visible)
						{
							obj->setVisibility(visible);
						}
					}
				}
				const double dWorld = car.worldDist + 1.6 * track.speed[k];
				mrpt::viz::CCamera cam;
				setOrbitCamera(
					cam, track.target[k] + ahead * (0.15 * dWorld) + offset, yawDeg + 180 - 20,
					worldElevation, dWorld, 55);
				worldRenderer->setCamera(cam);
				worldRenderer->render_RGB(worldScene, worldImg);
				tWorld += tic.Tac();
				nWorld++;
			}

			if (toStdout)
			{
				writeRaw(lidarImg, frames);
				if (withWorld)
				{
					writeRaw(worldImg, frames);
				}
			}
			else
			{
				savePng(lidarImg, frameFile(out, "lidar", k));
				if (withWorld)
				{
					savePng(worldImg, frameFile(out, "world", k));
				}
			}
			const size_t done = k - kFirst + 1;
			if (done % 200 == 0 || k == kLast)
			{
				std::fprintf(
					stderr,
					"[bench-video-panels] %zu/%zu frames: data %.1f ms, lidar %.1f ms, world %.1f "
					"ms per frame; map %zu points\n",
					done, kLast - kFirst + 1, 1e3 * tData / done, 1e3 * tLidar / done,
					nWorld ? 1e3 * tWorld / nWorld : 0.0, map.points().size());
			}
		}
		if (frames)
		{
			std::fclose(frames);
		}
		lidarRenderer.reset();
		worldRenderer.reset();
	}
	catch (const std::exception& e)
	{
		std::fprintf(stderr, "Error: %s\n", e.what());
		return 1;
	}
	return 0;
}
