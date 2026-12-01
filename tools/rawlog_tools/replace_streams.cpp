/* Copies a rawlog, taking the observations it shares with a reference rawlog
 * of the same sequence from the reference: an observation of IN is replaced
 * by the next one of REF when both have the same class, sensor label and
 * timestamp. Every other object of IN is copied unchanged. Used to give a
 * render with extra sensors the exact data of the render it extends (two
 * renders can differ at the float rounding level when their trajectory
 * files were densified on machines with different numerical libraries).
 *
 * Usage: replace-streams REF.rawlog IN.rawlog OUT.rawlog
 * Exit code 0 if every object of REF was used, in order.
 */
#include <mrpt/io/CFileGZInputStream.h>
#include <mrpt/io/CFileGZOutputStream.h>
#include <mrpt/maps/CGenericPointsMap.h>
#include <mrpt/obs/CObservation.h>
#include <mrpt/serialization/CArchive.h>

#include <cstdio>
#include <map>
#include <memory>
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
	if (argc != 4)
	{
		std::fprintf(stderr, "Usage: %s REF.rawlog IN.rawlog OUT.rawlog\n", argv[0]);
		return 2;
	}
	// Keeps the point map classes linked and registered, for deserialization:
	[[maybe_unused]] const auto* pointsClass = CLASS_ID(mrpt::maps::CGenericPointsMap);
	mrpt::io::CFileGZInputStream fr(argv[1]);
	mrpt::io::CFileGZInputStream fi(argv[2]);
	mrpt::io::CFileGZOutputStream fo(argv[3]);
	auto ref = mrpt::serialization::archiveFrom(fr);
	auto in = mrpt::serialization::archiveFrom(fi);
	auto out = mrpt::serialization::archiveFrom(fo);
	bool failed = false;
	size_t nIn = 0;
	std::map<std::string, size_t> replaced;
	auto next = readObject(ref, argv[1], failed);
	for (;;)
	{
		const auto obj = readObject(in, argv[2], failed);
		if (!obj)
		{
			break;
		}
		nIn++;
		if (next && sameStream(obj, next))
		{
			out << *next;
			replaced[std::dynamic_pointer_cast<mrpt::obs::CObservation>(next)->sensorLabel]++;
			next = readObject(ref, argv[1], failed);
		}
		else
		{
			out << *obj;
		}
	}
	std::printf("objects: %zu, taken from the reference:", nIn);
	for (const auto& [label, n] : replaced)
	{
		std::printf(" %s %zu", label.c_str(), n);
	}
	std::printf("\n");
	if (next)
	{
		std::fprintf(stderr, "The reference has objects left that the input does not match\n");
		return 1;
	}
	return failed ? 1 : 0;
}
