/* Copies a rawlog without the observations of some sensors. Every other
 * object is copied unchanged.
 *
 * Usage: drop-streams IN.rawlog OUT.rawlog LABEL...
 * Exit code 0 if the input was read to the end.
 */
#include <mrpt/io/CFileGZInputStream.h>
#include <mrpt/io/CFileGZOutputStream.h>
#include <mrpt/maps/CGenericPointsMap.h>
#include <mrpt/obs/CObservation.h>
#include <mrpt/serialization/CArchive.h>

#include <cstdio>
#include <map>
#include <string>

int main(int argc, char **argv) {
  if (argc < 4) {
    std::fprintf(stderr, "Usage: %s IN.rawlog OUT.rawlog LABEL...\n", argv[0]);
    return 2;
  }
  // Keeps the point map classes linked and registered, for deserialization:
  [[maybe_unused]] const auto *pointsClass =
      CLASS_ID(mrpt::maps::CGenericPointsMap);
  std::map<std::string, size_t> dropped;
  for (int i = 3; i < argc; i++) {
    dropped[argv[i]] = 0;
  }
  mrpt::io::CFileGZInputStream fi(argv[1]);
  mrpt::io::CFileGZOutputStream fo(argv[2]);
  auto in = mrpt::serialization::archiveFrom(fi);
  auto out = mrpt::serialization::archiveFrom(fo);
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
    if (auto o = std::dynamic_pointer_cast<mrpt::obs::CObservation>(obj); o) {
      if (auto it = dropped.find(o->sensorLabel); it != dropped.end()) {
        it->second++;
        continue;
      }
    }
    out << *obj;
    nObj++;
  }
  std::printf("objects kept: %zu", nObj);
  for (const auto &[label, n] : dropped) {
    std::printf(", %s dropped: %zu", label.c_str(), n);
  }
  std::printf("\n");
  return 0;
}
