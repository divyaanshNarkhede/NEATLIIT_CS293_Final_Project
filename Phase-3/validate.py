import json
import sys

def validate_phase3_testcase(graph_file: str, query_file: str):
    """Validate Phase 3 test case files"""
    
    with open(graph_file, 'r') as f:
        graph = json.load(f)
    
    with open(query_file, 'r') as f:
        queries = json.load(f)
    
    print("=== Phase 3 Test Case Validation ===")
    
    # Graph validation
    print(f"\nGraph: {graph['meta']['id']}")
    print(f"  Nodes: {len(graph['nodes'])}")
    print(f"  Edges: {len(graph['edges'])}")
    
    node_ids = set(node['id'] for node in graph['nodes'])
    edge_ids = set(edge['id'] for edge in graph['edges'])
    
    print(f"  Unique node IDs: {len(node_ids)}")
    print(f"  Unique edge IDs: {len(edge_ids)}")
    
    # Query validation
    print(f"\nDelivery Scheduling Problem:")
    print(f"  Orders: {len(queries['orders'])}")
    print(f"  Drivers: {queries['fleet']['num_delievery_guys']}")
    print(f"  Depot node: {queries['fleet']['depot_node']}")
    
    # Check node existence
    graph_node_ids = set(node['id'] for node in graph['nodes'])
    missing_nodes = set()
    
    depot = queries['fleet']['depot_node']
    if depot not in graph_node_ids:
        missing_nodes.add(depot)
    
    for order in queries['orders']:
        if order['pickup'] not in graph_node_ids:
            missing_nodes.add(order['pickup'])
        if order['dropoff'] not in graph_node_ids:
            missing_nodes.add(order['dropoff'])
    
    if missing_nodes:
        print(f"  ❌ ERROR: Missing nodes in graph: {sorted(list(missing_nodes))[:10]}{'...' if len(missing_nodes) > 10 else ''}")
        return False
    else:
        print("  ✓ All referenced nodes exist in graph")
    
    # Check order IDs
    order_ids = [order['order_id'] for order in queries['orders']]
    if len(order_ids) != len(set(order_ids)):
        print("  ❌ ERROR: Duplicate order IDs found")
        return False
    else:
        print("  ✓ All order IDs are unique")
    
    # Check for valid pickup/dropoff pairs
    invalid_pairs = 0
    for order in queries['orders']:
        if order['pickup'] == order['dropoff']:
            invalid_pairs += 1
    
    if invalid_pairs > 0:
        print(f"  ⚠️  WARNING: {invalid_pairs} orders have same pickup and dropoff")
    else:
        print("  ✓ All orders have distinct pickup/dropoff nodes")
    
    print("\n✅ Test case validation PASSED")
    return True

if __name__ == "__main__":
    if len(sys.argv) != 3:
        print("Usage: python validate_phase3_testcase.py <graph.json> <queries.json>")
        sys.exit(1)
    
    success = validate_phase3_testcase(sys.argv[1], sys.argv[2])
    sys.exit(0 if success else 1)