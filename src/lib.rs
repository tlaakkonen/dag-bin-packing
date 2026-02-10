use std::{collections::{BTreeSet, HashMap}};
use petgraph::{Direction, graph::{DiGraph, NodeIndex}, stable_graph::StableDiGraph};

// We assume that try_add is independent of order!
pub trait BinState: Clone + Send + Sync {
    type Node: Send + Sync;
    type Context: Send + Sync;

    fn new_empty(context: &Self::Context) -> Self;
    fn try_add(&mut self, node: &Self::Node, context: &Self::Context) -> bool;

    #[allow(unused_variables)]
    fn score(&self, context: &Self::Context) -> i32 {
        -1
    }

    // An upper bound on what the score would be if try_add succeeded. Return None if unknown
    #[allow(unused_variables)]
    fn try_add_score(&self, node: &Self::Node, context: &Self::Context) -> Option<i32> {
        None
    }
}

#[derive(Debug, Copy, Clone)]
pub enum Objective {
    SumMaxMin,
    SumMinMax,
    MaxSumMin,
    MaxMinSum,
    MinMaxSum,
    MinSumMax
}

type SearchNodeIndex = NodeIndex;
type DAGNodeIndex = NodeIndex;
type DAGNodeSet = im_rc::OrdSet<DAGNodeIndex>;

#[derive(Debug, Clone, Copy)]
enum SearchNode {
    Root,
    ClosedBin {
        start: SearchNodeIndex,
        score: (i32, i32, i32)
    }
}

#[derive(Debug, Clone)]
struct OpenBin<S> {
    start: SearchNodeIndex,
    state: S
}

impl<S: BinState> OpenBin<S> {
    fn score(&self, objective: &Objective, context: &S::Context, search_graph: &StableDiGraph<SearchNode, DAGNodeIndex>) -> (i32, i32, i32) {
        match search_graph[self.start] {
            SearchNode::Root => {
                let s = self.state.score(context);
                (s, s, s)
            },
            SearchNode::ClosedBin { score, .. } => {
                let s = self.state.score(context);
                match objective {
                    Objective::MaxMinSum => (score.0.max(s), score.1.min(s), score.2 + s),
                    Objective::MaxSumMin => (score.0.max(s), score.1 + s, score.2.min(s)),
                    Objective::SumMaxMin => (score.0 + s, score.1.max(s), score.2.min(s)),
                    Objective::SumMinMax => (score.0 + s, score.1.min(s), score.2.max(s)),
                    Objective::MinMaxSum => (score.0.min(s), score.1.max(s), score.2 + s),
                    Objective::MinSumMax => (score.0.min(s), score.1 + s, score.2.max(s))
                }
            }
        }
    }

    fn potential_score(&self, item: &S::Node, objective: &Objective, context: &S::Context, search_graph: &StableDiGraph<SearchNode, DAGNodeIndex>) -> Option<(i32, i32, i32)> {
        match search_graph[self.start] {
            SearchNode::Root => {
                let s = self.state.try_add_score(item, context)?;
                Some((s, s, s))
            },
            SearchNode::ClosedBin { score, .. } => {
                let s = self.state.try_add_score(item, context)?;
                Some(match objective {
                    Objective::MaxMinSum => (score.0.max(s), score.1.min(s), score.2 + s),
                    Objective::MaxSumMin => (score.0.max(s), score.1 + s, score.2.min(s)),
                    Objective::SumMaxMin => (score.0 + s, score.1.max(s), score.2.min(s)),
                    Objective::SumMinMax => (score.0 + s, score.1.min(s), score.2.max(s)),
                    Objective::MinMaxSum => (score.0.min(s), score.1.max(s), score.2 + s),
                    Objective::MinSumMax => (score.0.min(s), score.1 + s, score.2.max(s))
                })
            }
        }
    }
}

#[derive(Debug, Clone)]
struct SearchHead<S> {
    visited: DAGNodeSet,
    frontier: DAGNodeSet,
    open: Vec<OpenBin<S>>
}

impl<S: BinState> SearchHead<S> {
    fn advance<E>(&mut self, item: DAGNodeIndex, dag: &DiGraph<S::Node, E>, context: &S::Context) -> bool {
        // Update the toposort of the DAG
        self.visited.insert(item);
        self.frontier.remove(&item);
        dag.neighbors_directed(item, Direction::Outgoing)
            .filter(|&n| dag
                .neighbors_directed(n, Direction::Incoming)
                .all(|nn| self.visited.contains(&nn)))
            .for_each(|n| { self.frontier.insert(n); });

        // Try to add the new item to all the open bins and prune those that fail
        self.open.retain_mut(|bin| bin.state.try_add(&dag[item], context));

        // Return whether this head is now infeasible
        !self.open.is_empty()
    }

    fn close_best(&mut self, here: SearchNodeIndex, objective: &Objective, context: &S::Context, search_graph: &StableDiGraph<SearchNode, DAGNodeIndex>) -> SearchNode {        
        // Compute the best bin to close at this location
        let best = self.open.iter()
            .max_by_key(|bin| bin.score(objective, context, search_graph))
            .expect("there must be at least one open bin");
        let start = best.start;
        let score = best.score(objective, context, search_graph);
        
        // Add a new bin that points to it
        self.open.push(OpenBin { start: here, state: S::new_empty(context) });

        // Return the node data for the closed bin at this location
        SearchNode::ClosedBin { start, score }
    }

    fn merge_from(&mut self, other: &mut SearchHead<S>) {
        self.open.append(&mut other.open);

        if self.open.len() > self.visited.len() {
            // Bins that start at the same location are equal
            // because we assume that BinState does NOT depend 
            // on the order that elements are added.
            self.open.sort_by_key(|o| std::cmp::Reverse(o.start));
            self.open.dedup_by_key(|o| o.start);
        }
    }

    fn best_score(&self, objective: &Objective, context: &S::Context, search_graph: &StableDiGraph<SearchNode, DAGNodeIndex>) -> (i32, i32, i32) {
        self.open.iter()
            .map(|o| o.score(objective, context, search_graph))
            .max().expect("there must be at least one open bin")
    }

    fn best_potential_score(&self, item: &S::Node, objective: &Objective, context: &S::Context, search_graph: &StableDiGraph<SearchNode, DAGNodeIndex>) -> Option<(i32, i32, i32)> {
        self.open.iter()
            .flat_map(|o| o.potential_score(item, objective, context, search_graph))
            .max()
    }

    fn prune(&mut self, width: usize, objective: &Objective, context: &S::Context, search_graph: &StableDiGraph<SearchNode, DAGNodeIndex>) -> bool {
        if self.open.len() <= width { return false }
        self.open.sort_by_key(|o| o.score(objective, context, search_graph));
        self.open.reverse();
        self.open.truncate(width);
        true
    }
}

#[derive(Debug)]
pub struct Solution {
    pub bins: Vec<Vec<DAGNodeIndex>>,
    pub score: Option<(i32, i32, i32)>,
    pub max_beam: usize,
    pub optimal: bool,
    pub search_nodes: usize
}

#[derive(Debug, Copy, Clone, PartialEq, Eq, PartialOrd, Ord)]
struct BeamKey {
    score: (i32, i32, i32),
    node: SearchNodeIndex
}

#[derive(Debug)]
struct BeamValue<S> {
    score: (i32, i32, i32),
    head: SearchHead<S>
}

#[derive(Debug)]
struct Beam<S> {
    priority: BTreeSet<BeamKey>,
    heads: HashMap<SearchNodeIndex, BeamValue<S>>,
    width: usize
}

struct DrainBeam<S> {
    heads: HashMap<SearchNodeIndex, BeamValue<S>>,
    priority: std::iter::Rev<std::collections::btree_set::IntoIter<BeamKey>>
}

impl<S> Iterator for DrainBeam<S> {
    type Item = (SearchNodeIndex, SearchHead<S>);
    fn next(&mut self) -> Option<Self::Item> {
        let key = self.priority.next()?;
        Some((key.node, self.heads.remove(&key.node)?.head))
    }
}

impl<S: BinState> Beam<S> {
    fn new(width: usize) -> Beam<S> {
        Beam {
            priority: BTreeSet::new(),
            heads: HashMap::new(),
            width
        }
    }

    fn drain(&mut self) -> DrainBeam<S> {
        DrainBeam {
            heads: std::mem::replace(&mut self.heads, HashMap::new()),
            priority: std::mem::replace(&mut self.priority, BTreeSet::new()).into_iter().rev()
        }
    }

    fn iter_mut(&mut self) -> impl Iterator<Item=(SearchNodeIndex, &mut SearchHead<S>)> {
        self.heads.iter_mut().map(|(&node, value)| (node, &mut value.head))
    }

    fn feasible(&self, potential_score: Option<(i32, i32, i32)>) -> bool {
        if self.priority.len() >= self.width 
            && let Some(first) = self.priority.first() 
            && let Some(potential_score) = potential_score {
            potential_score > first.score 
        } else {
            true
        }
    }

    #[must_use]
    fn add(&mut self, score: (i32, i32, i32), node: SearchNodeIndex, mut head: SearchHead<S>) -> Option<(SearchNodeIndex, DAGNodeSet)> {
        if let Some(prev) = self.heads.get_mut(&node) {
            if prev.score < score {
                let prev_key = BeamKey { score: prev.score, node };
                let new_key = BeamKey { score, node };
                self.priority.remove(&prev_key);
                self.priority.insert(new_key);
                prev.score = score;
            }

            prev.head.merge_from(&mut head);
            None
        } else {
            let removed = if self.priority.len() >= self.width && let Some(first) = self.priority.first() {
                if score <= first.score { return Some((node, head.visited)) }
                let first_key = self.priority.pop_first().unwrap();
                let value = self.heads.remove(&first_key.node).unwrap();
                Some((first_key.node, value.head.visited))
            } else {
                None
            };

            self.priority.insert(BeamKey { score, node });
            self.heads.insert(node, BeamValue { score, head });
            removed
        }
    }

    fn is_empty(&self) -> bool {
        self.priority.is_empty()
    }

    fn len(&self) -> usize {
        self.priority.len()
    }
}

#[derive(Debug)]
pub struct Solver<'g, S: BinState, E=()> {
    context: &'g S::Context,
    dag: &'g DiGraph<S::Node, E>,
    dyn_width: Option<usize>,
    max_beam: usize,
    pruned_dyn: bool,
    objective: Objective,
    search_graph: StableDiGraph<SearchNode, DAGNodeIndex>,
    trans_table: HashMap<DAGNodeSet, SearchNodeIndex>,
    beam: Beam<S>,
    count: usize
}

impl<'g, S: BinState, E: Send + Sync> Solver<'g, S, E> {
    pub fn new(
        context: &'g S::Context, dag: &'g DiGraph<S::Node, E>, 
        objective: Objective, beam_width: usize, dyn_width: Option<usize>
    ) -> Self {
        assert!(beam_width > 0, "beam width must be positive");

        let mut search_graph = StableDiGraph::new();
        let root_id = search_graph.add_node(SearchNode::Root);
        

        let mut trans_table = HashMap::new();
        trans_table.insert(DAGNodeSet::new(), root_id);


        let root_head = SearchHead {
            visited: DAGNodeSet::new(),
            frontier: dag.node_indices()
                .filter(|&n| dag
                    .neighbors_directed(n, Direction::Incoming)
                    .next().is_none())
                .collect(),
            open: vec![OpenBin { start: root_id, state: S::new_empty(context) }]
        };
        let mut beam = Beam::new(beam_width);
        let _ = beam.add(root_head.best_score(&objective, context, &search_graph), root_id, root_head);

        Solver {
            context, dag, dyn_width, objective,
            search_graph, trans_table, beam,
            max_beam: 1, pruned_dyn: false, count: 0
        }
    }

    pub fn advance(&mut self) {
        self.count += 1;
        if self.count % 256 == 0 {
            self.garbage_collect();
        }

        for (from, head) in self.beam.drain() {
            for &item in &head.frontier {
                let potential_score = head.best_potential_score(&self.dag[item], &self.objective, self.context, &self.search_graph);
                if !self.beam.feasible(potential_score) { continue }
                
                let mut head = head.clone();
                if !head.advance(item, &self.dag, self.context) { return }

                let node = if let Some(&node) = self.trans_table.get(&head.visited) {
                    node
                } else {
                    let node = self.search_graph.add_node(SearchNode::Root);
                    self.trans_table.insert(head.visited.clone(), node);
                    node
                };

                self.search_graph.add_edge(from, node, item);

                if let Some(dyn_width) = self.dyn_width {
                    self.pruned_dyn |= head.prune(dyn_width, &self.objective, self.context, &self.search_graph);
                }

                let score = head.best_score(&self.objective, self.context, &self.search_graph);
                if let Some((idx, set)) = self.beam.add(score, node, head) {
                    self.search_graph.remove_node(idx);
                    self.trans_table.remove(&set);
                }
            }
        }

        for (node, head) in self.beam.iter_mut() {
            self.search_graph[node] = head.close_best(node, &self.objective, self.context, &self.search_graph);
        }

        assert!(self.beam.len() <= self.beam.width);
        self.max_beam = self.max_beam.max(self.beam.len());
    }

    fn garbage_collect(&mut self) {
        loop {
            let mut progress = false;
            self.search_graph.retain_nodes(|g, n| {
                let keep = self.beam.heads.contains_key(&n) || g.neighbors_directed(n , Direction::Outgoing).next().is_some();
                progress |= !keep;
                keep
            });
            if !progress { break }
        }

        self.trans_table.retain(|_, v| {
            self.search_graph.contains_node(*v)
        });
    }

    #[cfg(feature = "indicatif")]
    pub fn solve_progress(&mut self) -> Option<Solution> {
        let pb = indicatif::ProgressBar::new(self.dag.node_count() as u64)
            .with_style(indicatif::ProgressStyle::with_template(
                "[{elapsed}, eta {eta}] {bar:40.cyan/blue} {pos:>7}/{len:7} {msg}"
            ).unwrap().progress_chars("=>-"));
        let sol = self.solve_internal(|| pb.inc(1));
        pb.finish_and_clear();
        sol
    }

    pub fn solve(&mut self) -> Option<Solution> {
        self.solve_internal(|| ())
    }

    fn solve_internal(&mut self, mut advance_cb: impl FnMut()) -> Option<Solution> {
        while !self.beam.is_empty() {
            self.advance();
            advance_cb();
        }

        let end = *self.trans_table.get(&self.dag.node_indices().collect())?;
        let score = match self.search_graph[end] {
            SearchNode::Root => None,
            SearchNode::ClosedBin { score, .. } => Some(score)
        };

        let (path, bounds) = self.optimal_search_ordering();
        let mut bins = Vec::new();
        let mut bin = Vec::new();
        let mut j = 1;
        for i in 1..path.len() {
            bin.push(*self.search_graph.edges_connecting(path[i - 1], path[i]).next().unwrap().weight());
            if bounds[j] == path[i] {
                j += 1;
                bins.push(bin);
                bin = Vec::new();
            }
        }

        Some(Solution { 
            bins, score, max_beam: self.max_beam, 
            optimal: (self.max_beam < self.beam.width) && !self.pruned_dyn, 
            search_nodes: self.search_graph.node_count() 
        })
    }

   fn optimal_search_ordering(&self) -> (Vec<NodeIndex>, Vec<NodeIndex>) {
        let end = self.trans_table
            .get(&self.dag.node_indices().collect())
            .map(|r| *r)
            .expect("need to successfully solve first");

        let mut boundaries = Vec::new();
        let mut node = end;
        loop {
            boundaries.push(node);
            match self.search_graph[node] {
                SearchNode::Root => break,
                SearchNode::ClosedBin { start, .. } => node = start
            }
        }
        let mut bounds = boundaries.clone();
        bounds.reverse();

        let mut node = boundaries.pop().unwrap();
        let mut path = Vec::new();
        while let Some(target) = boundaries.pop() {
            let mut sp = petgraph::algo::astar(&self.search_graph, node, |n| n == target, |_| 1, |_| 0).unwrap().1;
            sp.pop();
            path.append(&mut sp);
            node = target;
        }
        path.push(node);
        (path, bounds)
    }
}

pub enum DotOptions {
    NoBinEdges,
    SolutionBinEdges,
    OptimalBinEdges,
    AllBinEdges
}

impl<'g, S: BinState, E: Send + Sync> Solver<'g, S, E> where S::Node: std::fmt::Debug {
    pub fn to_dot(&self, opts: DotOptions) -> String {
        use std::fmt::Write;
        use petgraph::visit::{IntoEdgeReferences, EdgeRef};

        let mut out = String::new();

        writeln!(&mut out, "digraph {{").unwrap();

        let end = self.trans_table.get(&self.dag.node_indices().collect()).copied();
        let (ordering, bounds) = self.optimal_search_ordering();
        
        for node in self.search_graph.node_indices() {
            match self.search_graph[node] {
                SearchNode::Root => {
                    writeln!(&mut out, "    n{} [label=\"\", color=red];", node.index()).unwrap();
                },
                SearchNode::ClosedBin { score, .. } => {
                    if Some(node) == end {
                        writeln!(&mut out, "    n{} [label=\"{:?}\", color=red];", node.index(), score).unwrap();
                    } else if ordering.contains(&node) {
                        writeln!(&mut out, "    n{} [label=\"{:?}\", color=green];", node.index(), score).unwrap();
                    } else {
                        writeln!(&mut out, "    n{} [label=\"{:?}\"];", node.index(), score).unwrap();
                    }
                }
            }
        }

        for e in self.search_graph.edge_references() {
            writeln!(&mut out, "    n{} -> n{} [label=\"{:?}\"];", e.source().index(), e.target().index(), &self.dag[*e.weight()]).unwrap();
        }

        for node in self.search_graph.node_indices() {
            if match opts {
                DotOptions::NoBinEdges => true,
                DotOptions::SolutionBinEdges => !bounds.contains(&node),
                DotOptions::OptimalBinEdges => !ordering.contains(&node),
                DotOptions::AllBinEdges => false
            } { continue }

            match self.search_graph[node] {
                SearchNode::Root => continue,
                SearchNode::ClosedBin { start, .. } => {
                    writeln!(&mut out, "    n{} -> n{} [color=blue, constraint=false];", node.index(), start.index()).unwrap();
                }
            }
        }

        writeln!(&mut out, "}}").unwrap();

        out
    }
}
