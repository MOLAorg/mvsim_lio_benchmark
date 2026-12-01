/* Exports the cameras and IMUs of a rawlog to the EuRoC / ASL folder layout,
 * with Kalibr calibration files, for visual-inertial odometry methods.
 *
 * Usage: rawlog-to-euroc [--gray] [--threads N] [--calib-only] IN.rawlog OUT_DIR
 *
 * Reads the sensor ground truth IN.gt.yaml (mvsim/dataset_gt/1, written by
 * mvsim-dataset-gen next to the rawlog) and writes into OUT_DIR:
 *   mav0/camN/data/<t_ns>.png, mav0/camN/data.csv, mav0/camN/sensor.yaml
 *   mav0/imuN/data.csv, mav0/imuN/sensor.yaml
 *   mav0/state_groundtruth_estimate0/data.csv  pose of imu0 in the world
 *                   (t_ns, p xyz, q wxyz), from the vehicle ground truth
 *   camchain.yaml   Kalibr camera chain: intrinsics, distortion, T_cam_imu
 *                   (imu0 to camera), T_cn_cnm1, timeshift_cam_imu
 *   imuN.yaml       Kalibr IMU noise parameters (continuous time)
 * Cameras and IMUs are numbered in the alphabetical order of their labels.
 * Times are the observation stamps in ns since the Unix epoch. Images are
 * copied verbatim, or converted to 8-bit grayscale with --gray, by N worker
 * threads (default 4). --calib-only writes only camchain.yaml and imuN.yaml
 * (from IN.gt.yaml; the rawlog and its images are not read).
 */
#include <mrpt/containers/yaml.h>
#include <mrpt/io/CFileGZInputStream.h>
#include <mrpt/maps/CGenericPointsMap.h>
#include <mrpt/math/CMatrixFixed.h>
#include <mrpt/obs/CObservationIMU.h>
#include <mrpt/obs/CObservationImage.h>
#include <mrpt/obs/CRawlog.h>
#include <mrpt/poses/CPose3D.h>
#include <mrpt/poses/CPose3DQuat.h>
#include <mrpt/serialization/CArchive.h>
#include <mrpt/system/filesystem.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <deque>
#include <filesystem>
#include <fstream>
#include <future>
#include <map>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace fs = std::filesystem;
using mrpt::containers::yaml;
using mrpt::poses::CPose3D;

namespace
{
struct Camera
{
	std::string label;
	std::string folder;	 // camN
	CPose3D pose;  // optical frame in the vehicle frame
	double clockOffset = 0;
	double rate = 0;
	int width = 0;
	int height = 0;
	double fx = 0;
	double fy = 0;
	double cx = 0;
	double cy = 0;
	std::string model;	// Kalibr distortion model
	std::vector<double> coeffs;
	std::FILE* csv = nullptr;
	int64_t count = 0;
};

struct Imu
{
	std::string label;
	std::string folder;	 // imuN
	CPose3D pose;
	double clockOffset = 0;
	double rate = 0;
	double gyroWhite = 0;
	double gyroWalk = 0;
	double accWhite = 0;
	double accWalk = 0;
	std::FILE* csv = nullptr;
	int64_t count = 0;
};

// MRPT clock ticks (100 ns) between its epoch (1601) and the Unix epoch.
constexpr int64_t kUnixEpochTicks = INT64_C(116444736) * INT64_C(1000000000);

int64_t toNs(mrpt::Clock::time_point t)
{
	return (t.time_since_epoch().count() - kUnixEpochTicks) * 100;
}

std::vector<double> numbers(const yaml& n)
{
	std::vector<double> v;
	for (const auto& e : n.asSequence())
	{
		v.push_back(e.as<double>());
	}
	return v;
}

CPose3D poseOf(const yaml& s)
{
	const auto xyz = numbers(s["pose_in_vehicle"]["xyz"]);
	const auto q = numbers(s["pose_in_vehicle"]["quat_xyzw"]);
	if (xyz.size() != 3 || q.size() != 4)
	{
		throw std::runtime_error("Malformed pose_in_vehicle");
	}
	return CPose3D(mrpt::poses::CPose3DQuat(
		xyz[0], xyz[1], xyz[2], mrpt::math::CQuaternionDouble(q[3], q[0], q[1], q[2])));
}

// A float that YAML 1.1 readers (Kalibr, PyYAML) parse as a number: with a
// decimal point, and without rounding noise around zero.
std::string fmt(double v)
{
	if (std::abs(v) < 1e-12)
	{
		v = 0;
	}
	char tmp[40];
	std::snprintf(tmp, sizeof(tmp), "%.12g", v);
	std::string s = tmp;
	if (s.find_first_of(".ni") == std::string::npos)
	{
		const auto e = s.find('e');
		s.insert(e == std::string::npos ? s.size() : e, ".0");
	}
	return s;
}

std::FILE* openFile(const std::string& path)
{
	std::FILE* f = std::fopen(path.c_str(), "w");
	if (!f)
	{
		throw std::runtime_error("Cannot write " + path);
	}
	return f;
}

// Rows of the 4x4 homogeneous matrix of `p`, with the given indentation.
void writeMatrixRows(std::FILE* f, const CPose3D& p, const char* indent)
{
	const auto m = p.getHomogeneousMatrixVal<mrpt::math::CMatrixDouble44>();
	for (int r = 0; r < 4; r++)
	{
		std::fprintf(
			f, "%s- [%s, %s, %s, %s]\n", indent, fmt(m(r, 0)).c_str(), fmt(m(r, 1)).c_str(),
			fmt(m(r, 2)).c_str(), fmt(m(r, 3)).c_str());
	}
}

// EuRoC sensor.yaml: T_BS is the sensor pose in the body frame (imu0).
void writeTbs(std::FILE* f, const CPose3D& p)
{
	const auto m = p.getHomogeneousMatrixVal<mrpt::math::CMatrixDouble44>();
	std::fprintf(f, "T_BS:\n  cols: 4\n  rows: 4\n  data: [");
	for (int r = 0; r < 4; r++)
	{
		for (int c = 0; c < 4; c++)
		{
			std::fprintf(f, "%s%s", (r == 0 && c == 0) ? "" : ", ", fmt(m(r, c)).c_str());
		}
	}
	std::fprintf(f, "]\n");
}

std::string list(const std::vector<double>& v)
{
	std::string s = "[";
	for (size_t i = 0; i < v.size(); i++)
	{
		s += (i ? ", " : "") + fmt(v[i]);
	}
	return s + "]";
}

Camera readCamera(const std::string& label, const yaml& s)
{
	Camera c;
	c.label = label;
	c.pose = poseOf(s);
	c.clockOffset = s["clock_offset_s"].as<double>();
	c.rate = s["rate_hz"].as<double>();
	const auto in = s["intrinsics"];
	c.width = in["width"].as<int>();
	c.height = in["height"].as<int>();
	c.fx = in["fx"].as<double>();
	c.fy = in["fy"].as<double>();
	c.cx = in["cx"].as<double>();
	c.cy = in["cy"].as<double>();
	const std::string model = in["distortion"]["model"].as<std::string>();
	const auto k = numbers(in["distortion"]["coeffs"]);
	if (model == "none")
	{
		c.model = "radtan";
		c.coeffs = {0, 0, 0, 0};
	}
	else if (model == "plumb_bob")
	{
		// [k1, k2, p1, p2, k3]: Kalibr radtan has no k3.
		if (k.size() < 4)
		{
			throw std::runtime_error("plumb_bob needs 4 or 5 coefficients: " + label);
		}
		if (k.size() > 4 && k[4] != 0)
		{
			std::fprintf(
				stderr, "Warning: camera '%s' has k3 = %g, which radtan cannot represent.\n",
				label.c_str(), k[4]);
		}
		c.model = "radtan";
		c.coeffs.assign(k.begin(), k.begin() + 4);
	}
	else if (model == "kannala_brandt")
	{
		if (k.size() != 4)
		{
			throw std::runtime_error("kannala_brandt needs 4 coefficients: " + label);
		}
		c.model = "equidistant";
		c.coeffs = k;
	}
	else
	{
		throw std::runtime_error("Unknown distortion model '" + model + "' of " + label);
	}
	if (in.getOrDefault<double>("rolling_shutter_line_time_s", 0.0) != 0)
	{
		std::fprintf(
			stderr, "Warning: camera '%s' has a rolling shutter, not described by Kalibr files.\n",
			label.c_str());
	}
	return c;
}

Imu readImu(const std::string& label, const yaml& s)
{
	Imu m;
	m.label = label;
	m.pose = poseOf(s);
	m.clockOffset = s["clock_offset_s"].as<double>();
	m.rate = s["rate_hz"].as<double>();
	const auto in = s["intrinsics"];
	// MVSim gives the white noise as the std of each sample, and the bias
	// random walk as a continuous-time density; Kalibr wants both as densities.
	const double sqrtDt = std::sqrt(1.0 / m.rate);
	m.gyroWhite = in["gyroscope"]["noise"]["white_noise_std"].as<double>() * sqrtDt;
	m.gyroWalk = in["gyroscope"]["noise"]["random_walk_std"].as<double>();
	m.accWhite = in["accelerometer"]["noise"]["white_noise_std"].as<double>() * sqrtDt;
	m.accWalk = in["accelerometer"]["noise"]["random_walk_std"].as<double>();
	for (const char* ch : {"gyroscope", "accelerometer"})
	{
		const auto b = numbers(in[ch]["bias"]);
		const auto sc = numbers(in[ch]["scale"]);
		const bool ideal = b == std::vector<double>{0, 0, 0} && sc == std::vector<double>{1, 1, 1};
		if (!ideal)
		{
			std::fprintf(
				stderr,
				"Warning: IMU '%s' %s has a constant bias or scale factors, not described by "
				"Kalibr files.\n",
				label.c_str(), ch);
		}
	}
	return m;
}

// Vehicle ground truth (TUM) as the pose of `bodyOnVehicle` in the world, in
// the EuRoC ground truth format. TUM times are parsed as text, to keep all
// their digits.
size_t writeGroundTruth(
	const std::string& tumPath, const CPose3D& bodyOnVehicle, const fs::path& outDir)
{
	std::ifstream in(tumPath);
	if (!in)
	{
		return 0;
	}
	fs::create_directories(outDir);
	std::FILE* f = openFile((outDir / "data.csv").string());
	std::fprintf(
		f,
		"#timestamp [ns],p_RS_R_x [m],p_RS_R_y [m],p_RS_R_z [m],q_RS_w [],q_RS_x [],q_RS_y "
		"[],q_RS_z []\n");
	size_t n = 0;
	std::string line;
	while (std::getline(in, line))
	{
		std::istringstream ss(line);
		std::string stamp;
		double x = 0;
		double y = 0;
		double z = 0;
		double qx = 0;
		double qy = 0;
		double qz = 0;
		double qw = 0;
		if (line.empty() || line[0] == '#' || !(ss >> stamp >> x >> y >> z >> qx >> qy >> qz >> qw))
		{
			continue;
		}
		const auto dot = stamp.find('.');
		std::string frac = dot == std::string::npos ? "" : stamp.substr(dot + 1);
		frac.resize(9, '0');
		const int64_t tNs =
			std::stoll(stamp.substr(0, dot)) * INT64_C(1000000000) + std::stoll(frac.substr(0, 9));
		const CPose3D vehicle(
			mrpt::poses::CPose3DQuat(x, y, z, mrpt::math::CQuaternionDouble(qw, qx, qy, qz)));
		const mrpt::poses::CPose3DQuat body(vehicle + bodyOnVehicle);
		std::fprintf(
			f, "%lld,%.9f,%.9f,%.9f,%.9f,%.9f,%.9f,%.9f\n", static_cast<long long>(tNs), body.x(),
			body.y(), body.z(), body.quat().r(), body.quat().x(), body.quat().y(), body.quat().z());
		n++;
	}
	std::fclose(f);
	return n;
}

void writeCalibration(
	const std::string& dir, const std::vector<Camera>& cams, const std::vector<Imu>& imus)
{
	const CPose3D& imu0 = imus.front().pose;
	std::FILE* f = openFile(dir + "/camchain.yaml");
	for (size_t i = 0; i < cams.size(); i++)
	{
		const Camera& c = cams[i];
		std::fprintf(f, "%s:\n", c.folder.c_str());
		std::fprintf(f, "  camera_model: pinhole\n");
		std::fprintf(f, "  intrinsics: %s\n", list({c.fx, c.fy, c.cx, c.cy}).c_str());
		std::fprintf(f, "  distortion_model: %s\n", c.model.c_str());
		std::fprintf(f, "  distortion_coeffs: %s\n", list(c.coeffs).c_str());
		std::fprintf(f, "  resolution: [%d, %d]\n", c.width, c.height);
		// Kalibr transforms map points: T_cam_imu is the IMU pose in the camera frame.
		std::fprintf(f, "  T_cam_imu:\n");
		writeMatrixRows(f, imu0 - c.pose, "  ");
		if (i > 0)
		{
			std::fprintf(f, "  T_cn_cnm1:\n");
			writeMatrixRows(f, cams[i - 1].pose - c.pose, "  ");
		}
		// t_imu = t_cam + timeshift_cam_imu, for stamps of the same instant.
		std::fprintf(
			f, "  timeshift_cam_imu: %s\n", fmt(imus.front().clockOffset - c.clockOffset).c_str());
		std::fprintf(f, "  rostopic: /%s/image_raw\n", c.label.c_str());
		std::fprintf(f, "  mvsim_label: %s\n", c.label.c_str());
	}
	std::fclose(f);

	for (const Imu& m : imus)
	{
		std::FILE* y = openFile(dir + "/" + m.folder + ".yaml");
		std::fprintf(y, "rostopic: /%s/imu\n", m.label.c_str());
		std::fprintf(y, "update_rate: %s\n", fmt(m.rate).c_str());
		std::fprintf(
			y, "accelerometer_noise_density: %s  # m/s^2/sqrt(Hz)\n", fmt(m.accWhite).c_str());
		std::fprintf(
			y, "accelerometer_random_walk: %s  # m/s^3/sqrt(Hz)\n", fmt(m.accWalk).c_str());
		std::fprintf(
			y, "gyroscope_noise_density: %s  # rad/s/sqrt(Hz)\n", fmt(m.gyroWhite).c_str());
		std::fprintf(y, "gyroscope_random_walk: %s  # rad/s^2/sqrt(Hz)\n", fmt(m.gyroWalk).c_str());
		std::fprintf(y, "mvsim_label: %s\n", m.label.c_str());
		std::fclose(y);
	}
}

void writeSensorYamls(
	const std::vector<Camera>& cams, const std::vector<Imu>& imus, const fs::path& mav)
{
	const CPose3D& imu0 = imus.front().pose;
	for (const Camera& c : cams)
	{
		std::FILE* f = openFile((mav / c.folder / "sensor.yaml").string());
		std::fprintf(f, "sensor_type: camera\ncomment: %s\n", c.label.c_str());
		writeTbs(f, c.pose - imu0);
		std::fprintf(f, "rate_hz: %s\n", fmt(c.rate).c_str());
		std::fprintf(f, "resolution: [%d, %d]\n", c.width, c.height);
		std::fprintf(f, "camera_model: pinhole\n");
		std::fprintf(f, "intrinsics: %s\n", list({c.fx, c.fy, c.cx, c.cy}).c_str());
		std::fprintf(
			f, "distortion_model: %s\n",
			c.model == "radtan" ? "radial-tangential" : c.model.c_str());
		std::fprintf(f, "distortion_coefficients: %s\n", list(c.coeffs).c_str());
		std::fclose(f);
	}
	for (const Imu& m : imus)
	{
		std::FILE* f = openFile((mav / m.folder / "sensor.yaml").string());
		std::fprintf(f, "sensor_type: imu\ncomment: %s\n", m.label.c_str());
		writeTbs(f, m.pose - imu0);
		std::fprintf(f, "rate_hz: %s\n", fmt(m.rate).c_str());
		std::fprintf(f, "gyroscope_noise_density: %s\n", fmt(m.gyroWhite).c_str());
		std::fprintf(f, "gyroscope_random_walk: %s\n", fmt(m.gyroWalk).c_str());
		std::fprintf(f, "accelerometer_noise_density: %s\n", fmt(m.accWhite).c_str());
		std::fprintf(f, "accelerometer_random_walk: %s\n", fmt(m.accWalk).c_str());
		std::fclose(f);
	}
}

void writeImage(const mrpt::img::CImage& img, bool gray, const std::string& outPng)
{
	if (!gray && img.isExternallyStored())
	{
		const std::string src = img.getExternalStorageFileAbsolutePath();
		if (mrpt::system::extractFileExtension(src) == "png")
		{
			fs::copy_file(src, outPng, fs::copy_options::overwrite_existing);
			return;
		}
	}
	const bool ok = gray ? img.grayscale().saveToFile(outPng) : img.saveToFile(outPng);
	img.unload();
	if (!ok)
	{
		throw std::runtime_error("Cannot write " + outPng);
	}
}

// Writes images in worker threads, with at most `max` in flight.
class ImageWriter
{
   public:
	explicit ImageWriter(size_t max) : max_(std::max<size_t>(1, max)) {}

	void add(const mrpt::img::CImage& img, bool gray, const std::string& outPng)
	{
		if (jobs_.size() >= max_)
		{
			jobs_.front().get();
			jobs_.pop_front();
		}
		jobs_.push_back(std::async(
			std::launch::async, [img, gray, outPng]() { writeImage(img, gray, outPng); }));
	}

	void finish()
	{
		while (!jobs_.empty())
		{
			jobs_.front().get();
			jobs_.pop_front();
		}
	}

   private:
	size_t max_;
	std::deque<std::future<void>> jobs_;
};
}  // namespace

int main(int argc, char** argv)
{
	bool gray = false;
	bool calibOnly = false;
	size_t threads = 4;
	std::vector<std::string> args;
	for (int i = 1; i < argc; i++)
	{
		const std::string a = argv[i];
		if (a == "--gray")
		{
			gray = true;
		}
		else if (a == "--calib-only")
		{
			calibOnly = true;
		}
		else if (a == "--threads" && i + 1 < argc)
		{
			threads = std::stoul(argv[++i]);
		}
		else
		{
			args.push_back(a);
		}
	}
	if (args.size() != 2)
	{
		std::fprintf(
			stderr, "Usage: %s [--gray] [--threads N] [--calib-only] IN.rawlog OUT_DIR\n", argv[0]);
		return 2;
	}
	const std::string rawlogPath = args[0];
	const std::string outDir = args[1];
	try
	{
		const std::string gtYamlPath = mrpt::system::fileNameChangeExtension(rawlogPath, "gt.yaml");
		if (!mrpt::system::fileExists(gtYamlPath))
		{
			throw std::runtime_error("Missing sensor ground truth " + gtYamlPath);
		}
		const yaml gt = yaml::FromFile(gtYamlPath);
		if (gt["format"].as<std::string>() != "mvsim/dataset_gt/1")
		{
			throw std::runtime_error("Unknown format of " + gtYamlPath);
		}

		// Sensors in the alphabetical order of their labels.
		std::vector<Camera> cams;
		std::vector<Imu> imus;
		for (const auto& [key, node] : gt["sensors"].asMap())
		{
			const std::string label = key.as<std::string>();
			const yaml s(node);
			const std::string type = s["type"].as<std::string>();
			if (type == "camera")
			{
				cams.push_back(readCamera(label, s));
				cams.back().folder = "cam" + std::to_string(cams.size() - 1);
			}
			else if (type == "imu")
			{
				imus.push_back(readImu(label, s));
				imus.back().folder = "imu" + std::to_string(imus.size() - 1);
			}
			else if (type == "depth_camera" || type == "rgbd_camera")
			{
				std::fprintf(
					stderr, "Warning: skipping '%s' (%s is not exported).\n", label.c_str(),
					type.c_str());
			}
		}
		if (cams.empty() || imus.empty())
		{
			throw std::runtime_error("The dataset needs at least one camera and one IMU");
		}
		if (calibOnly)
		{
			fs::create_directories(outDir);
			writeCalibration(outDir, cams, imus);
			std::printf(
				"Kalibr files of %zu cameras and %zu IMUs in %s\n", cams.size(), imus.size(),
				outDir.c_str());
			return 0;
		}
		std::map<std::string, Camera*> camByLabel;
		std::map<std::string, Imu*> imuByLabel;

		const fs::path mav = fs::path(outDir) / "mav0";
		for (Camera& c : cams)
		{
			fs::create_directories(mav / c.folder / "data");
			c.csv = openFile((mav / c.folder / "data.csv").string());
			std::fprintf(c.csv, "#timestamp [ns],filename\n");
			camByLabel[c.label] = &c;
		}
		for (Imu& m : imus)
		{
			fs::create_directories(mav / m.folder);
			m.csv = openFile((mav / m.folder / "data.csv").string());
			std::fprintf(
				m.csv,
				"#timestamp [ns],w_RS_S_x [rad s^-1],w_RS_S_y [rad s^-1],w_RS_S_z [rad s^-1],"
				"a_RS_S_x [m s^-2],a_RS_S_y [m s^-2],a_RS_S_z [m s^-2]\n");
			imuByLabel[m.label] = &m;
		}

		mrpt::img::CImage::setImagesPathBase(mrpt::obs::CRawlog::detectImagesDirectory(rawlogPath));
		mrpt::io::CFileGZInputStream fin(rawlogPath);
		auto arch = mrpt::serialization::archiveFrom(fin);
		ImageWriter images(threads);
		for (;;)
		{
			mrpt::serialization::CSerializable::Ptr obj;
			try
			{
				arch >> obj;
			}
			catch (const mrpt::serialization::CExceptionEOF&)
			{
				break;
			}
			if (!obj)
			{
				break;
			}
			if (auto o = std::dynamic_pointer_cast<mrpt::obs::CObservationImage>(obj); o)
			{
				const auto it = camByLabel.find(o->sensorLabel);
				if (it == camByLabel.end())
				{
					continue;
				}
				Camera& c = *it->second;
				const std::string name = std::to_string(toNs(o->timestamp)) + ".png";
				images.add(o->image, gray, (mav / c.folder / "data" / name).string());
				std::fprintf(
					c.csv, "%lld,%s\n", static_cast<long long>(toNs(o->timestamp)), name.c_str());
				c.count++;
			}
			else if (auto m = std::dynamic_pointer_cast<mrpt::obs::CObservationIMU>(obj); m)
			{
				const auto it = imuByLabel.find(m->sensorLabel);
				if (it == imuByLabel.end())
				{
					continue;
				}
				using namespace mrpt::obs;
				Imu& imu = *it->second;
				std::fprintf(imu.csv, "%lld", static_cast<long long>(toNs(m->timestamp)));
				for (const auto idx : {IMU_WX, IMU_WY, IMU_WZ, IMU_X_ACC, IMU_Y_ACC, IMU_Z_ACC})
				{
					std::fprintf(imu.csv, ",%.9g", m->rawMeasurements.at(idx));
				}
				std::fprintf(imu.csv, "\n");
				imu.count++;
			}
		}
		images.finish();
		for (Camera& c : cams)
		{
			std::fclose(c.csv);
			std::printf(
				"%s (%s): %lld images\n", c.folder.c_str(), c.label.c_str(),
				static_cast<long long>(c.count));
		}
		for (Imu& m : imus)
		{
			std::fclose(m.csv);
			std::printf(
				"%s (%s): %lld samples\n", m.folder.c_str(), m.label.c_str(),
				static_cast<long long>(m.count));
		}

		writeSensorYamls(cams, imus, mav);
		writeCalibration(outDir, cams, imus);

		const std::string gtTum =
			(fs::path(rawlogPath).parent_path() / gt["vehicle_ground_truth"].as<std::string>())
				.string();
		const size_t nGt =
			writeGroundTruth(gtTum, imus.front().pose, mav / "state_groundtruth_estimate0");
		std::printf("ground truth (%s at imu0): %zu poses\n", gtTum.c_str(), nGt);
	}
	catch (const std::exception& e)
	{
		std::fprintf(stderr, "Error: %s\n", e.what());
		return 1;
	}
	return 0;
}
