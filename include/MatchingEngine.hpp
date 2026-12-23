#ifndef MATCH_H
#define MATCH_H

#include <atomic>
#include <chrono>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include "ARGraph.hpp"

namespace vflib
{
	using MatchingSolution = std::vector<std::pair<nodeID_t, nodeID_t>>;
	using Clock = std::chrono::steady_clock;

	template <typename VFState>
	class MatchingVisitor
	{
	public:
		virtual bool operator()(VFState& state) = 0;
		virtual ~MatchingVisitor() = default;
	};

	template <typename VFState>
	class MatchingEngine
	{
	protected:
		std::vector<MatchingSolution> solutions;
		MatchingVisitor<VFState>* visit;
		std::atomic<size_t> solCount;
		bool storeSolutions;
		Clock::time_point first_solution_time;

		template <bool FirstOnly>
		bool Match(VFState& s)
		{
			if (s.IsGoal())
			{
				size_t prev = solCount.load(std::memory_order_relaxed);
				if (prev == 0)
					first_solution_time = Clock::now();
				solCount.store(prev + 1, std::memory_order_relaxed);

				if (storeSolutions)
				{
					MatchingSolution sol;
					s.GetCoreSet(sol);
					solutions.push_back(std::move(sol));
				}
				if (visit)
				{
					bool stop = (*visit)(s);
					return FirstOnly ? true : stop;
				}
				return FirstOnly;
			}

			if (s.IsDead())
				return false;

			nodeID_t n1 = NULL_NODE, n2 = NULL_NODE;
			while (s.NextPair(&n1, &n2, n1, n2))
			{
				if (s.IsFeasiblePair(n1, n2))
				{
					VFState s1(s);
					s1.AddPair(n1, n2);
					if (Match<FirstOnly>(s1))
						return true;
				}
			}
			return false;
		}

	public:
		explicit MatchingEngine(bool storeSolutions = false)
			: visit(nullptr), solCount(0), storeSolutions(storeSolutions), first_solution_time() {}

		MatchingEngine(MatchingVisitor<VFState>* visit, bool storeSolutions = false)
			: visit(visit), solCount(0), storeSolutions(storeSolutions), first_solution_time() {}

		virtual ~MatchingEngine() = default;

		inline size_t GetSolutionsCount() const { return solCount.load(); }

		inline void GetSolutions(std::vector<MatchingSolution>& sols) const
		{
			sols = solutions;
		}

		inline void EmptySolutions() { solutions.clear(); }

		virtual void ResetSolutionCounter()
		{
			solCount = 0;
			solutions.clear();
		}

		inline Clock::time_point GetFirstSolutionTime() const
		{
			return first_solution_time;
		}

		std::string SolutionToString(const MatchingSolution& sol) const
		{
			std::stringstream ss;
			for (const auto& kv : sol)
				ss << kv.first << "," << kv.second << ":";
			return ss.str();
		}

		virtual bool FindFirstMatching(VFState& s)
		{
			return Match<true>(s);
		}

		virtual bool FindAllMatchings(VFState& s)
		{
			return Match<false>(s);
		}
	};
}

#endif
