fn main() {
    let mut graph = petgraph::Graph::new();
    let mut vertices = Vec::new();
    let mut weights = Vec::new();
    for i in 0..4 {
        let w = rand::random_range(0..20);
        vertices.push(graph.add_node(w));
        weights.push(w);
        let w = rand::random_range(0..20);
        vertices.push(graph.add_node(w));
        weights.push(w);
        
        if i > 0 {
            graph.add_edge(vertices[2*(i - 1)], vertices[2*i], ());
            graph.add_edge(vertices[2*(i - 1) + 1], vertices[2*i + 1], ());
        }
    }

    #[derive(Debug, Clone)]
    struct BinPackingState(usize);
    #[derive(Debug, Clone)]
    struct BinPackingContext(usize);

    impl dag_bin_packing::BinState for BinPackingState {
        type Context = BinPackingContext;
        type Node = usize;

        fn new_empty(context: &Self::Context) -> Self {
            BinPackingState(0)
        }

        fn try_add(&mut self, node: &Self::Node, context: &Self::Context) -> bool {
            if self.0 + *node <= context.0 {
                self.0 += *node;
                true
            } else {
                false
            }
        }

        fn score(&self, context: &Self::Context) -> i32 {
            -1
        }
    }


    let mut solver = dag_bin_packing::Solver::<'_, BinPackingState>::new(
        &BinPackingContext(20), &graph, dag_bin_packing::Objective::SumMinMax, 1, None
    );
    let sol1 = solver.solve();

    let mut solver = dag_bin_packing::Solver::<'_, BinPackingState>::new(
        &BinPackingContext(20), &graph, dag_bin_packing::Objective::SumMinMax, 8, None
    );
    let sol = solver.solve();
    println!("{}", solver.to_dot(dag_bin_packing::DotOptions::NoBinEdges));
    println!("{:?}", sol1);
    println!("{:?}", sol);
    println!("{:?}", weights);
}