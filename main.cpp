#include <chrono>
#include <cstdint>
#include <fstream>
#include <iostream>
#include <memory>
#include <string>
#include <vector>

#include "VFLib.h"
#include "Options.hpp"

using namespace vflib;

static double elapsedSec(Clock::time_point a, Clock::time_point b)
{
	return std::chrono::duration<double>(b - a).count();
}

int32_t main(int32_t argc, char** argv)
{
	Options opt;
	if (!GetOptions(opt, argc, argv))
		return -1;

	auto t_start = Clock::now();
	std::ifstream graphInPat(opt.pattern);
	std::ifstream graphInTarg(opt.target);

	std::unique_ptr<ARGLoader<data_t, edge_t>> pattloader(CreateLoader<data_t, edge_t>(opt, graphInPat));
	std::unique_ptr<ARGLoader<data_t, edge_t>> targloader(CreateLoader<data_t, edge_t>(opt, graphInTarg));
	if (!pattloader || !targloader)
	{
		std::cerr << "Invalid format: " << opt.format << std::endl;
		return -1;
	}

	ARGraph<data_t, edge_t> patt_graph(pattloader.get());
	ARGraph<data_t, edge_t> targ_graph(targloader.get());

	if (opt.verbose)
		std::cout << "Loaded in: " << elapsedSec(t_start, Clock::now()) << std::endl;

	std::unique_ptr<MatchingEngine<state_t>> me(CreateMatchingEngine(opt));
	if (!me)
		return -1;

	std::vector<uint32_t> class_patt;
	std::vector<uint32_t> class_targ;
	uint32_t classes_count = 0;

	t_start = Clock::now();
	FastCheck<data_t, data_t, edge_t, edge_t> check(&patt_graph, &targ_graph);
	const bool fast_ok = check.CheckSubgraphIsomorphism();
	if (fast_ok)
	{
		if (opt.verbose)
			std::cout << "FastCheck in: " << elapsedSec(t_start, Clock::now()) << std::endl;

		t_start = Clock::now();
		NodeClassifier<data_t, edge_t> classifier(&targ_graph);
		NodeClassifier<data_t, edge_t> classifier2(&patt_graph, classifier);
		class_patt = classifier2.GetClasses();
		class_targ = classifier.GetClasses();
		classes_count = classifier2.CountClasses();

		if (opt.verbose)
			std::cout << "Classification in: " << elapsedSec(t_start, Clock::now()) << std::endl;
	}

	double totalExecTime = 0.0;
	double timeFirst = 0.0;
	int rep = 0;
	do
	{
		rep++;
		me->ResetSolutionCounter();
		auto iter_start = Clock::now();

		if (fast_ok)
		{
			VF3NodeSorter<data_t, edge_t, SubIsoNodeProbability<data_t, edge_t>> sorter(&targ_graph);
			std::vector<nodeID_t> sorted = sorter.SortNodes(&patt_graph);
			state_t s0(&patt_graph, &targ_graph, class_patt.data(), class_targ.data(),
				classes_count, sorted.data(), opt.edgeInduced);

			if (opt.firstOnly)
				me->FindFirstMatching(s0);
			else
				me->FindAllMatchings(s0);
		}

		auto iter_end = Clock::now();
		totalExecTime += elapsedSec(iter_start, iter_end);
		if (!opt.firstOnly && me->GetSolutionsCount() > 0)
			timeFirst += elapsedSec(iter_start, me->GetFirstSolutionTime());
	} while (totalExecTime < opt.repetitionTimeLimit);

	double timeAll = totalExecTime / rep;
	timeFirst = opt.firstOnly ? timeAll : (timeFirst / rep);

	if (opt.storeSolutions)
	{
		std::vector<MatchingSolution> solutions;
		me->GetSolutions(solutions);
		std::cout << "Solution Found" << std::endl;
		for (const auto& sol : solutions)
			std::cout << me->SolutionToString(sol) << std::endl;
	}

	std::cout << me->GetSolutionsCount() << " " << timeFirst << " " << timeAll << std::endl;
	return 0;
}
