//
//  vf3_sub_state.hpp
//  VF2Plus
//
//  Created by Vincenzo Carletti on 12/11/14.
//  Copyright (c) 2014 Vincenzo Carletti. All rights reserved.
//

#ifndef VF3_PARALLEL_SUB_STATE_HPP
#define VF3_PARALLEL_SUB_STATE_HPP

#include <cstring>
#include <iostream>
#include <memory>
#include <utility>
#include <vector>
#include "ARGraph.hpp"

typedef unsigned char node_dir_t;
#define NODE_DIR_NONE 0
#define NODE_DIR_IN	1
#define NODE_DIR_OUT 2
#define NODE_DIR_BOTH 3

namespace vflib
{

/*----------------------------------------------------------
 * class VF3ParallelSubState
 * A representation of the SSR current state
 * See vf2_state.cc for more details.
 ---------------------------------------------------------*/
template <typename Node1, typename Node2,
typename Edge1, typename Edge2,
typename NodeComparisonFunctor = EqualityComparator<Node1, Node2>,
typename EdgeComparisonFunctor = EqualityComparator<Edge1, Edge2> >
class VF3ParallelSubState
{
private:
  //Comparison functors for nodes and edges
  NodeComparisonFunctor nf;
  EdgeComparisonFunctor ef;

  //Graphs to analyze
  ARGraph<Node1, Edge1> *g1;
  ARGraph<Node2, Edge2> *g2;

  //Size of each graph
  int n1, n2;

  nodeID_t *order;     //Order to traverse node on the first graph

  //CORE SET SIZES
  int core_len;       //Current length of the core set
  int orig_core_len;  //Core set length of the previous state
  //int *core_len_c;    //Core set length for each class

  int added_node1;    //Last added node

  bool edgeInduced; // If true, the algorithm solves the edge-induced subgraph isomorphism problem

  //nodeID_t* predecessors;  //Previous node in the ordered sequence connected to a node

  struct SharedMeta {
    std::vector<std::vector<std::pair<nodeID_t, node_dir_t>>> all_preds;
    std::vector<std::vector<nodeID_t>> class_nodes;
    bool has_class_buckets = false;
  };

  std::vector<nodeID_t> core_1;
  std::vector<nodeID_t> core_2;
  std::vector<int32_t> core_len_c;
  std::shared_ptr<const SharedMeta> meta;

  //Per-state candidate iteration cursor
  uint32_t last_candidate_index;
  nodeID_t active_pred_pair;
  node_dir_t active_pred_dir;

  /* Structures for classes */
  uint32_t *class_1;       //Classes for nodes of the first graph
  uint32_t *class_2;       //Classes for nodes of the second graph
  uint32_t classes_count;  //Number of classes

  //PRIVATE METHODS
  void BackTrack();
  void ComputeFirstGraphTraversing();
  void print_terminal(int c);

public:
  static long long instance_count;
  VF3ParallelSubState(){}
  VF3ParallelSubState(ARGraph<Node1, Edge1> *g1, ARGraph<Node2, Edge2> *g2,
		  uint32_t* class_1, uint32_t* class_2, uint32_t nclass,
                nodeID_t* order = NULL, bool edgeInduced = false);
  VF3ParallelSubState(const VF3ParallelSubState &state);
  ~VF3ParallelSubState(){}
  VF3ParallelSubState& operator=(const VF3ParallelSubState& state);
  ARGraph<Node1, Edge1> *GetGraph1() { return g1; }
  ARGraph<Node2, Edge2> *GetGraph2() { return g2; }
  bool NextPair(nodeID_t *pn1, nodeID_t *pn2, nodeID_t prev_n1=NULL_NODE, nodeID_t prev_n2=NULL_NODE);
  bool IsFeasiblePair(nodeID_t n1, nodeID_t n2);
  void AddPair(nodeID_t n1, nodeID_t n2);
  inline bool IsGoal() { return core_len==n1; };
  inline bool IsDead(){return false; };

  int CoreLen() { return core_len; }
  
  inline void GetCoreSet(std::vector<std::pair<nodeID_t, nodeID_t> >& core)
	{
		uint32_t i;
		core.resize(n1);
		for (i = 0; i < n1; i++)
		{
			if (core_1[i] != NULL_NODE)
			{
				core[i] = std::pair<nodeID_t, nodeID_t>(i, core_1[i]);
			}
		}
	}
};


/*----------------------------------------------------------
 * VF3ParallelSubState::VF3ParallelSubState(g1, g2)
 * Constructor. Makes an empty state.
 ---------------------------------------------------------*/
template <typename Node1, typename Node2,
typename Edge1, typename Edge2,
typename NodeComparisonFunctor, typename EdgeComparisonFunctor>
VF3ParallelSubState<Node1,Node2,Edge1,Edge2,NodeComparisonFunctor,EdgeComparisonFunctor>
	::VF3ParallelSubState(ARGraph<Node1, Edge1> *ag1, ARGraph<Node2, Edge2> *ag2,
			uint32_t* class_1, uint32_t* class_2, uint32_t nclass, nodeID_t* order, bool edgeInduced):
      edgeInduced(edgeInduced),
      core_1(ag1->NodeCount(), NULL_NODE),
      core_2(ag2->NodeCount(), NULL_NODE),
      core_len_c(nclass, 0)
{
  assert(class_1!=NULL && class_2!=NULL);

  g1=ag1;
  g2=ag2;
  n1=g1->NodeCount();
  n2=g2->NodeCount();
  last_candidate_index = 0;
  active_pred_pair = NULL_NODE;
  active_pred_dir = NODE_DIR_NONE;

  this->order = order;
  this->class_1 = class_1;
  this->class_2 = class_2;
  this->classes_count = nclass;
  core_len=orig_core_len=0;

  added_node1=NULL_NODE;

  ComputeFirstGraphTraversing();
}


/*----------------------------------------------------------
 * VF3ParallelSubState::VF3ParallelSubState(state)
 * Copy constructor.
 ---------------------------------------------------------*/
template <typename Node1, typename Node2,
typename Edge1, typename Edge2,
typename NodeComparisonFunctor, typename EdgeComparisonFunctor>
VF3ParallelSubState<Node1,Node2,Edge1,Edge2,NodeComparisonFunctor,EdgeComparisonFunctor>::
	VF3ParallelSubState(const VF3ParallelSubState &state):
	edgeInduced(state.edgeInduced),
	core_1(state.core_1), core_2(state.core_2), core_len_c(state.core_len_c),
	meta(state.meta)
{
  g1=state.g1;
  g2=state.g2;
  n1=state.n1;
  n2=state.n2;

  order=state.order;
  class_1 = state.class_1;
  class_2 = state.class_2;
  classes_count = state.classes_count;
  last_candidate_index = state.last_candidate_index;
  active_pred_pair = NULL_NODE;
  active_pred_dir = NODE_DIR_NONE;
  core_len=orig_core_len=state.core_len;
  added_node1=NULL_NODE;
}



template <typename Node1, typename Node2,
typename Edge1, typename Edge2,
typename NodeComparisonFunctor, typename EdgeComparisonFunctor>
VF3ParallelSubState<Node1,Node2,Edge1,Edge2,NodeComparisonFunctor,EdgeComparisonFunctor>&
	VF3ParallelSubState<Node1,Node2,Edge1,Edge2,NodeComparisonFunctor,EdgeComparisonFunctor>
	::operator=(const VF3ParallelSubState &state)
{
	if(this != &state)
	{
	  core_1 = state.core_1;
	  core_2 = state.core_2;
	  core_len_c = state.core_len_c;
	  meta = state.meta;
	  edgeInduced = state.edgeInduced;

	  g1=state.g1;
	  g2=state.g2;
	  n1=state.n1;
	  n2=state.n2;

	  order=state.order;
	  class_1 = state.class_1;
	  class_2 = state.class_2;
	  classes_count = state.classes_count;
	  last_candidate_index = state.last_candidate_index;
	  active_pred_pair = NULL_NODE;
	  active_pred_dir = NODE_DIR_NONE;
	  core_len=orig_core_len=state.core_len;
	  added_node1=NULL_NODE;
	}
	return *this;
}

template <typename Node1, typename Node2,
typename Edge1, typename Edge2,
typename NodeComparisonFunctor, typename EdgeComparisonFunctor>
void VF3ParallelSubState<Node1,Node2,Edge1,Edge2,NodeComparisonFunctor,EdgeComparisonFunctor>::ComputeFirstGraphTraversing(){
  auto m = std::make_shared<SharedMeta>();
  m->all_preds.resize(n1);

  std::vector<bool> inserted(n1, false);
  for(nodeID_t depth = 0; depth < n1; depth++)
  {
    nodeID_t node = order[depth];
    inserted[node] = true;

    uint32_t in_cnt = g1->InEdgeCount(node);
    for(uint32_t e = 0; e < in_cnt; e++)
    {
      nodeID_t other = g1->GetInEdge(node, e);
      if(!inserted[other])
      {
        m->all_preds[other].emplace_back(node, NODE_DIR_IN);
      }
    }

    uint32_t out_cnt = g1->OutEdgeCount(node);
    for(uint32_t e = 0; e < out_cnt; e++)
    {
      nodeID_t other = g1->GetOutEdge(node, e);
      if(!inserted[other])
      {
        m->all_preds[other].emplace_back(node, NODE_DIR_OUT);
      }
    }
  }

  if (classes_count > 1)
  {
    m->has_class_buckets = true;
    m->class_nodes.resize(classes_count);
    for (nodeID_t v = 0; v < n2; ++v)
    {
      if (class_2[v] < classes_count)
        m->class_nodes[class_2[v]].push_back(v);
    }
  }

  meta = std::move(m);
}

template <typename Node1, typename Node2,
typename Edge1, typename Edge2,
typename NodeComparisonFunctor, typename EdgeComparisonFunctor>
bool VF3ParallelSubState<Node1,Node2,Edge1,Edge2,NodeComparisonFunctor,EdgeComparisonFunctor>
	::NextPair(nodeID_t *pn1, nodeID_t *pn2,nodeID_t prev_n1, nodeID_t prev_n2)
{
  const nodeID_t curr_n1 = order[core_len];
  const uint32_t c = class_1[curr_n1];
  const uint32_t min_in1 = g1->InEdgeCount(curr_n1);
  const uint32_t min_out1 = g1->OutEdgeCount(curr_n1);
  const auto& preds = meta->all_preds[curr_n1];

  if(!preds.empty())
  {
    if (prev_n2 == NULL_NODE)
    {
      last_candidate_index = 0;
      if (preds.size() == 1)
      {
        active_pred_pair = core_1[preds[0].first];
        active_pred_dir = preds[0].second;
      }
      else
      {
        uint32_t best_deg = UINT32_MAX;
        for (const auto& pr : preds)
        {
          nodeID_t target_p = core_1[pr.first];
          uint32_t deg = (pr.second == NODE_DIR_IN)
            ? g2->InEdgeCount(target_p)
            : g2->OutEdgeCount(target_p);
          if (deg < best_deg)
          {
            best_deg = deg;
            active_pred_pair = target_p;
            active_pred_dir = pr.second;
            if (deg == 0) break;
          }
        }
      }
    }
    else
    {
      last_candidate_index++;
    }

    if (active_pred_dir == NODE_DIR_IN)
    {
      const uint32_t pred_set_size = g2->InEdgeCount(active_pred_pair);
      const nodeID_t* nbrs = g2->GetInEdgeSet(active_pred_pair);
      while(last_candidate_index < pred_set_size)
      {
        nodeID_t cand = nbrs[last_candidate_index];
        if(core_2[cand] == NULL_NODE && class_2[cand] == c &&
           g2->InEdgeCount(cand) >= min_in1 && g2->OutEdgeCount(cand) >= min_out1)
        {
          *pn1 = curr_n1;
          *pn2 = cand;
          return true;
        }
        last_candidate_index++;
      }
      return false;
    }
    else
    {
      const uint32_t pred_set_size = g2->OutEdgeCount(active_pred_pair);
      const nodeID_t* nbrs = g2->GetOutEdgeSet(active_pred_pair);
      while(last_candidate_index < pred_set_size)
      {
        nodeID_t cand = nbrs[last_candidate_index];
        if(core_2[cand] == NULL_NODE && class_2[cand] == c &&
           g2->InEdgeCount(cand) >= min_in1 && g2->OutEdgeCount(cand) >= min_out1)
        {
          *pn1 = curr_n1;
          *pn2 = cand;
          return true;
        }
        last_candidate_index++;
      }
      return false;
    }
  }
  else if (meta->has_class_buckets)
  {
    if (prev_n2 == NULL_NODE)
      last_candidate_index = 0;
    else
      last_candidate_index++;

    const auto& bucket = meta->class_nodes[c];
    const uint32_t bsz = static_cast<uint32_t>(bucket.size());
    while (last_candidate_index < bsz)
    {
      nodeID_t cand = bucket[last_candidate_index];
      if (core_2[cand] == NULL_NODE &&
          g2->InEdgeCount(cand) >= min_in1 && g2->OutEdgeCount(cand) >= min_out1)
      {
        *pn1 = curr_n1;
        *pn2 = cand;
        return true;
      }
      last_candidate_index++;
    }
    return false;
  }
  else
  {
    if(prev_n2 == NULL_NODE)
      prev_n2 = 0;
    else
      prev_n2++;

    while (prev_n2 < n2 &&
           (core_2[prev_n2] != NULL_NODE || class_2[prev_n2] != c ||
            g2->InEdgeCount(prev_n2) < min_in1 || g2->OutEdgeCount(prev_n2) < min_out1))
    {
      prev_n2++;
    }

    if (prev_n2 < n2) {
      *pn1 = curr_n1;
      *pn2 = prev_n2;
      return true;
    }
    return false;
  }
}


/*---------------------------------------------------------------
 * bool VF3ParallelSubState::IsFeasiblePair(node1, node2)
 * Returns true if (node1, node2) can be added to the state
 * NOTE:
 *   The attribute compatibility check (methods CompatibleNode
 *   and CompatibleEdge of ARGraph) is always performed
 *   applying the method to g1, and passing the attribute of
 *   g1 as first argument, and the attribute of g2 as second
 *   argument. This may be important if the compatibility
 *   criterion is not symmetric.
 --------------------------------------------------------------*/
template <typename Node1, typename Node2,
typename Edge1, typename Edge2,
typename NodeComparisonFunctor, typename EdgeComparisonFunctor>
bool VF3ParallelSubState<Node1,Node2,Edge1,Edge2,NodeComparisonFunctor,EdgeComparisonFunctor>::IsFeasiblePair(nodeID_t node1, nodeID_t node2)
{
  //std::cout<<"\nIF: " <<node1<<" " << node2;
  //print_core(core_1, core_2, core_len);
  assert(node1<n1);
  assert(node2<n2);
  assert(core_1[node1]==NULL_NODE);
  assert(core_2[node2]==NULL_NODE);

  if(!nf(g1->GetNodeAttr(node1), g2->GetNodeAttr(node2)))
    return false;

  if(g1->InEdgeCount(node1) > g2->InEdgeCount(node2)
    || g1->OutEdgeCount(node1) > g2->OutEdgeCount(node2))
    return false;

  int i, other1, other2, c_other;
  Edge1 eattr1;
  Edge2 eattr2;

  // Check the 'out' edges of node1
  for(i=0; i<g1->OutEdgeCount(node1); i++)
    { other1=g1->GetOutEdge(node1, i, eattr1);
      c_other = class_1[other1];
      if (core_1[other1] != NULL_NODE)
        { other2=core_1[other1];
          if (!g2->HasEdge(node2, other2, eattr2) ||
              !ef(eattr1, eattr2))
            return false;
        }
    }

  // Check the 'in' edges of node1
  for(i=0; i<g1->InEdgeCount(node1); i++)
    { other1=g1->GetInEdge(node1, i, eattr1);
      c_other = class_1[other1];
      if (core_1[other1]!=NULL_NODE)
        { other2=core_1[other1];
          if (!g2->HasEdge(other2, node2, eattr2) ||
              !ef(eattr1, eattr2))
            return false;
        }
    }


  // Check the 'out' and 'in' edges of node2 (only enforced for node-induced isomorphism)
  if (!edgeInduced)
  {
    const uint32_t out2 = g2->OutEdgeCount(node2);
    if (out2 > 4u * static_cast<uint32_t>(core_len))
    {
      for (int k = 0; k < core_len; ++k)
      {
        other1 = order[k];
        if (!g1->HasEdge(node1, other1) && g2->HasEdge(node2, core_1[other1]))
          return false;
      }
    }
    else
    {
      const nodeID_t* out2_nbrs = g2->GetOutEdgeSet(node2);
      for (uint32_t j = 0; j < out2; ++j)
      {
        other2 = out2_nbrs[j];
        if (core_2[other2] != NULL_NODE)
        {
          other1 = core_2[other2];
          if (!g1->HasEdge(node1, other1))
            return false;
        }
      }
    }

    const uint32_t in2 = g2->InEdgeCount(node2);
    if (in2 > 4u * static_cast<uint32_t>(core_len))
    {
      for (int k = 0; k < core_len; ++k)
      {
        other1 = order[k];
        if (!g1->HasEdge(other1, node1) && g2->HasEdge(core_1[other1], node2))
          return false;
      }
    }
    else
    {
      const nodeID_t* in2_nbrs = g2->GetInEdgeSet(node2);
      for (uint32_t j = 0; j < in2; ++j)
      {
        other2 = in2_nbrs[j];
        if (core_2[other2] != NULL_NODE)
        {
          other1 = core_2[other2];
          if (!g1->HasEdge(other1, node1))
            return false;
        }
      }
    }
  }
  //std::cout << "\nIs Feasible: " << node1 << " " << node2;
  return true;

}



/*--------------------------------------------------------------
 * void VF3ParallelSubState::AddPair(node1, node2)
 * Adds a pair to the Core set of the state.
 * Precondition: the pair must be feasible
 -------------------------------------------------------------*/
template <typename Node1, typename Node2,
typename Edge1, typename Edge2,
typename NodeComparisonFunctor, typename EdgeComparisonFunctor>
void VF3ParallelSubState<Node1,Node2,Edge1,Edge2,NodeComparisonFunctor,
EdgeComparisonFunctor>::AddPair(nodeID_t node1, nodeID_t node2)
{

  /*std::cout<<"\nAP:";
  print_core(core_1,core_2,n1);
  std::cout<<" <- "<< node1 <<":"<< node2;*/

  assert(node1<n1);
  assert(node2<n2);
  assert(core_len<n1);
  assert(core_len<n2);
  assert(class_1[node1] == class_2[node2]);

  //Updating the core length
  core_len++;
  added_node1=node1;
  int node_c = class_1[node1];
  core_len_c[node_c]++;

  //Inserting nodes into the core set
  core_1[node1]=node2;
  core_2[node2]=node1;

}

}
#endif
