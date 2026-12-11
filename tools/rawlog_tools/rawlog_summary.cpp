/* Prints, as JSON, what a rawlog holds: the number of observations per sensor
 * label and class, the classes of any other object, and per label the point
 * fields of point clouds, the data slots present in IMU readings and the GNSS
 * message types. Meant for checks of a release (e.g. that no stream or field
 * beyond the expected ones is there).
 *
 * Usage: rawlog-summary IN.rawlog
 * Exit code 0 if the input was read to the end.
 */
#include <mrpt/io/CFileGZInputStream.h>
#include <mrpt/maps/CGenericPointsMap.h>
#include <mrpt/obs/CObservation.h>
#include <mrpt/obs/CObservationGPS.h>
#include <mrpt/obs/CObservationIMU.h>
#include <mrpt/obs/CObservationPointCloud.h>
#include <mrpt/serialization/CArchive.h>

#include <cstdio>
#include <map>
#include <set>
#include <string>
#include <type_traits>
#include <vector>

namespace {

struct Stream {
  std::map<std::string, size_t> classes;
  std::set<std::string> pointFields;
  std::set<int> imuSlots;
  std::set<int> gnssTypes;
};

void addFields(std::set<std::string> &out, const std::string &type,
               const std::vector<std::string> &names) {
  for (const auto &n : names) {
    out.insert(type + ":" + n);
  }
}

template <class T> std::string jsonList(const std::set<T> &s) {
  std::string out = "[";
  for (const auto &v : s) {
    if (out.size() > 1) {
      out += ", ";
    }
    if constexpr (std::is_same_v<T, std::string>) {
      out += "\"" + v + "\"";
    } else {
      out += std::to_string(v);
    }
  }
  return out + "]";
}

} // namespace

int main(int argc, char **argv) {
  if (argc != 2) {
    std::fprintf(stderr, "Usage: %s IN.rawlog\n", argv[0]);
    return 2;
  }
  // Keeps the point map classes linked and registered, for deserialization:
  [[maybe_unused]] const auto *pointsClass =
      CLASS_ID(mrpt::maps::CGenericPointsMap);
  mrpt::io::CFileGZInputStream fi(argv[1]);
  auto in = mrpt::serialization::archiveFrom(fi);
  std::map<std::string, Stream> streams;
  std::map<std::string, size_t> others;
  size_t nObj = 0;
  for (;;) {
    mrpt::serialization::CSerializable::Ptr obj;
    try {
      in >> obj;
    } catch (const mrpt::serialization::CExceptionEOF &) {
      break;
    } catch (const std::exception &e) {
      std::fprintf(stderr, "Read error after %zu objects: %s\n", nObj,
                   e.what());
      return 1;
    }
    if (!obj) {
      break;
    }
    nObj++;
    auto o = std::dynamic_pointer_cast<mrpt::obs::CObservation>(obj);
    if (!o) {
      others[obj->GetRuntimeClass()->className]++;
      continue;
    }
    Stream &s = streams[o->sensorLabel];
    s.classes[o->GetRuntimeClass()->className]++;
    if (auto pc =
            std::dynamic_pointer_cast<mrpt::obs::CObservationPointCloud>(o);
        pc && pc->pointcloud) {
      const auto &m = *pc->pointcloud;
      addFields(s.pointFields, "float", m.getPointFieldNames_float());
      addFields(s.pointFields, "double", m.getPointFieldNames_double());
      addFields(s.pointFields, "uint16", m.getPointFieldNames_uint16());
      addFields(s.pointFields, "uint8", m.getPointFieldNames_uint8());
      addFields(s.pointFields, "uint32", m.getPointFieldNames_uint32());
    }
    if (auto imu = std::dynamic_pointer_cast<mrpt::obs::CObservationIMU>(o);
        imu) {
      for (size_t i = 0; i < imu->dataIsPresent.size(); i++) {
        if (imu->dataIsPresent[i]) {
          s.imuSlots.insert(static_cast<int>(i));
        }
      }
    }
    if (auto gps = std::dynamic_pointer_cast<mrpt::obs::CObservationGPS>(o);
        gps) {
      for (const auto &[type, msg] : gps->messages) {
        s.gnssTypes.insert(static_cast<int>(type));
      }
    }
  }
  std::printf("{\n  \"objects\": %zu,\n  \"other_classes\": {", nObj);
  bool first = true;
  for (const auto &[cls, n] : others) {
    std::printf("%s\"%s\": %zu", first ? "" : ", ", cls.c_str(), n);
    first = false;
  }
  std::printf("},\n  \"streams\": {");
  first = true;
  for (const auto &[label, s] : streams) {
    std::printf("%s\n    \"%s\": {\"classes\": {", first ? "" : ",",
                label.c_str());
    first = false;
    bool firstCls = true;
    for (const auto &[cls, n] : s.classes) {
      std::printf("%s\"%s\": %zu", firstCls ? "" : ", ", cls.c_str(), n);
      firstCls = false;
    }
    std::printf("}, \"point_fields\": %s, \"imu_slots\": %s, "
                "\"gnss_types\": %s}",
                jsonList(s.pointFields).c_str(), jsonList(s.imuSlots).c_str(),
                jsonList(s.gnssTypes).c_str());
  }
  std::printf("\n  }\n}\n");
  return 0;
}
