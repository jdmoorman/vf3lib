#ifndef OPTIONS_HPP
#define OPTIONS_HPP

#ifndef WIN32
#include <unistd.h>
#endif

#include <cinttypes>
#include <cstdlib>
#include <iostream>
#include <string>
#include "VFLib.h"

#define VF3PGSS (1)
#define VF3PWLS (2)

struct OptionStructure
{
	char* pattern = nullptr;
	char* target = nullptr;
	bool undirected = false;
	bool storeSolutions = false;
	bool firstOnly = false;
#ifdef VF3P
	int8_t algo = 1;
	int16_t cpu = -1;
	int16_t numOfThreads = 1;
	int16_t ssrHighLimit = 3;
	int16_t ssrLocalStackLimit = 10;
#endif
	bool verbose = false;
	std::string format = "vf";
	float repetitionTimeLimit = 1.0f;
	bool edgeInduced = false;
	bool symmetryBreaking = false;
	bool uniqueEmbeddings = false;
	bool nodeCover = false;
	bool validateMCSP = false;
};

using Options = OptionStructure;

inline void PrintUsage()
{
	std::string outstring = "vf3 [pattern] [target] ";
#ifdef VF3P
	outstring += "-c [start cpu] -t [# of threads] -a [version id] -h [SSR high limit] -l [local stack limit] ";
#endif
	outstring += "-u -s -e -y -U -C -M -f [graph format]";
	std::cout << outstring << std::endl;
}

inline bool GetOptions(Options& opt, int argc, char** argv)
{
#ifdef VF3P
	const char* optionstring = ":a:c:t:r:f:h:l:suevyUCM";
#else
	const char* optionstring = ":r:f:suveFyUCM";
#endif

	int option;
	while ((option = getopt(argc, argv, optionstring)) != -1)
	{
		switch (option)
		{
#ifdef VF3P
			case 'a': opt.algo = static_cast<int8_t>(std::atoi(optarg)); break;
			case 'c': opt.cpu = static_cast<int16_t>(std::atoi(optarg)); break;
			case 't': opt.numOfThreads = static_cast<int16_t>(std::atoi(optarg)); break;
			case 'h': opt.ssrHighLimit = static_cast<int16_t>(std::atoi(optarg)); break;
			case 'l': opt.ssrLocalStackLimit = static_cast<int16_t>(std::atoi(optarg)); break;
#endif
			case 's': opt.storeSolutions = true; break;
			case 'r': opt.repetitionTimeLimit = static_cast<float>(std::atof(optarg)); break;
			case 'e': opt.edgeInduced = true; break;
			case 'u': opt.undirected = true; break;
			case 'v': opt.verbose = true; break;
			case 'f': opt.format = std::string(optarg); break;
			case 'y': opt.symmetryBreaking = true; break;
			case 'U': opt.symmetryBreaking = true; opt.uniqueEmbeddings = true; break;
			case 'C': opt.nodeCover = true; opt.edgeInduced = true; break;
			case 'M': opt.validateMCSP = true; break;
#ifndef VF3P
			case 'F': opt.firstOnly = true; break;
#endif
			case '?':
				PrintUsage();
				return false;
		}
	}
	if (optind + 2 > argc)
	{
		PrintUsage();
		return false;
	}

	opt.pattern = argv[optind];
	opt.target = argv[optind + 1];
	return true;
}

template <typename Node, typename Edge>
vflib::ARGLoader<Node, Edge>* CreateLoader(const Options& opt, std::istream& in)
{
	if (opt.format == "vf")
		return new vflib::FastStreamARGLoader<Node, Edge>(in, opt.undirected);
	if (opt.format == "edge")
		return new vflib::EdgeStreamARGLoader<Node, Edge>(in, opt.undirected);
	return nullptr;
}

inline vflib::MatchingEngine<state_t>* CreateMatchingEngine(const Options& opt)
{
#ifdef VF3P
	switch (opt.algo)
	{
		case VF3PGSS:
			return new vflib::ParallelMatchingEngine<state_t>(opt.numOfThreads, opt.storeSolutions, opt.cpu);
		case VF3PWLS:
			return new vflib::ParallelMatchingEngineWLS<state_t>(
				opt.numOfThreads, opt.storeSolutions, opt.cpu, opt.ssrHighLimit, opt.ssrLocalStackLimit);
		default:
			std::cout << "Wrong Algorithm Selected\n"
			          << "1: VF3P with GSS Only\n"
			          << "2: VF3P with Local Stack and limited depth\n";
			return nullptr;
	}
#elif defined(VF3) || defined(VF3L)
	return new vflib::MatchingEngine<state_t>(opt.storeSolutions);
#endif
}

#endif
