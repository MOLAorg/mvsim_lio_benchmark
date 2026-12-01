/* Copies a rawlog, taking the observations of some sensors (by label) from
 * another run of the same sequence, e.g. the GNSS of a run with a newer model.
 * The reference must have the same sensor streams (other sensors may be
 * cheaper, e.g. with fewer LiDAR rays or smaller images), so that its stream
 * order is the one the full run would have: the observations of the given
 * sensors are taken from it, and every other one from the input, which must
 * match it (same class, sensor label and timestamp). The input observations of
 * the given sensors are dropped.
 *
 * Usage: splice-streams REF.rawlog IN.rawlog OUT.rawlog LABEL [LABEL ...]
 * Exit code 0 if both rawlogs match.
 */
#include <mrpt/io/CFileGZInputStream.h>
#include <mrpt/io/CFileGZOutputStream.h>
#include <mrpt/maps/CGenericPointsMap.h>
#include <mrpt/obs/CObservation.h>
#include <mrpt/serialization/CArchive.h>

#include <cstdio>
#include <map>
#include <set>
#include <string>

namespace
{
mrpt::serialization::CSerializable::Ptr readObject(
	mrpt::serialization::CArchive& arch, const char* name, bool& failed)
{
	mrpt::serialization::CSerializable::Ptr obj;
	try
	{
		arch >> obj;
	}
	catch (const mrpt::serialization::CExceptionEOF&)
	{
		return {};
	}
	catch (const std::exception& e)
	{
		std::fprintf(stderr, "Read error in %s: %s\n", name, e.what());
		failed = true;
		return {};
	}
	return obj;
}

bool sameStream(
	const mrpt::serialization::CSerializable::Ptr& a,
	const mrpt::serialization::CSerializable::Ptr& b)
{
	const auto oa = std::dynamic_pointer_cast<mrpt::obs::CObservation>(a);
	const auto ob = std::dynamic_pointer_cast<mrpt::obs::CObservation>(b);
	if (!oa || !ob)
	{
		return false;
	}
	return std::string(oa->GetRuntimeClass()->className) ==
			   std::string(ob->GetRuntimeClass()->className) &&
		   oa->sensorLabel == ob->sensorLabel && oa->timestamp == ob->timestamp;
}
}  // namespace

int main(int argc, char** argv)
{
	if (argc < 5)
	{
		std::fprintf(
			stderr, "Usage: %s REF.rawlog IN.rawlog OUT.rawlog LABEL [LABEL ...]\n", argv[0]);
		return 2;
	}
	// Keeps the point map classes linked and registered, for deserialization:
	[[maybe_unused]] const auto* pointsClass = CLASS_ID(mrpt::maps::CGenericPointsMap);
	const std::set<std::string> labels(argv + 4, argv + argc);
	mrpt::io::CFileGZInputStream fr(argv[1]);
	mrpt::io::CFileGZInputStream fi(argv[2]);
	mrpt::io::CFileGZOutputStream fo(argv[3]);
	auto ref = mrpt::serialization::archiveFrom(fr);
	auto in = mrpt::serialization::archiveFrom(fi);
	auto out = mrpt::serialization::archiveFrom(fo);
	bool failed = false;
	std::map<std::string, size_t> dropped;
	std::map<std::string, size_t> taken;
	const auto isSpliced = [&](const mrpt::serialization::CSerializable::Ptr& obj)
	{
		const auto o = std::dynamic_pointer_cast<mrpt::obs::CObservation>(obj);
		return o && labels.count(o->sensorLabel) != 0;
	};
	// The next input object that is not an observation of the given sensors:
	const auto nextInput = [&]()
	{
		for (;;)
		{
			auto obj = readObject(in, argv[2], failed);
			if (!obj || !isSpliced(obj))
			{
				return obj;
			}
			dropped[std::dynamic_pointer_cast<mrpt::obs::CObservation>(obj)->sensorLabel]++;
		}
	};
	size_t nRef = 0;
	while (const auto r = readObject(ref, argv[1], failed))
	{
		nRef++;
		if (isSpliced(r))
		{
			out << *r;
			taken[std::dynamic_pointer_cast<mrpt::obs::CObservation>(r)->sensorLabel]++;
			continue;
		}
		const auto obj = nextInput();
		if (!obj || !sameStream(r, obj))
		{
			std::fprintf(
				stderr, "Reference object %zu: %s\n", nRef,
				obj ? "the input does not match it" : "the input ended before");
			return 1;
		}
		out << *obj;
	}
	if (nextInput())
	{
		std::fprintf(stderr, "The input has objects left after the reference\n");
		return 1;
	}
	std::printf("reference objects: %zu; input dropped:", nRef);
	for (const auto& [label, n] : dropped)
	{
		std::printf(" %s %zu", label.c_str(), n);
	}
	std::printf("; taken from the reference:");
	for (const auto& [label, n] : taken)
	{
		std::printf(" %s %zu", label.c_str(), n);
	}
	std::printf("\n");
	return failed ? 1 : 0;
}
