import json
import sys
import math
from typing import List, Dict, Set, Tuple

class Phase3Validator:
    def __init__(self, graph_file: str, query_file: str, output_file: str):
        self.graph_file = graph_file
        self.query_file = query_file
        self.output_file = output_file
        
        self.graph = None
        self.queries = None
        self.output = None
        
        self.node_coords = {}  # node_id -> (lat, lon)
        self.edge_info = {}    # (u, v) -> edge_data
        
    def load_files(self) -> bool:
        """Load all required JSON files"""
        try:
            with open(self.graph_file, 'r') as f:
                self.graph = json.load(f)
            print(f"✓ Loaded graph with {len(self.graph['nodes'])} nodes and {len(self.graph['edges'])} edges")
            
            with open(self.query_file, 'r') as f:
                self.queries = json.load(f)
            print(f"✓ Loaded queries with {len(self.queries['orders'])} orders and {self.queries['fleet']['num_delievery_guys']} drivers")
            
            with open(self.output_file, 'r') as f:
                self.output = json.load(f)
            print(f"✓ Loaded output with {len(self.output['assignments'])} driver assignments")
            
            return True
            
        except FileNotFoundError as e:
            print(f"❌ Error: File not found - {e}")
            return False
        except json.JSONDecodeError as e:
            print(f"❌ Error: Invalid JSON - {e}")
            return False
    
    def build_graph_data(self):
        """Build efficient data structures for graph lookup"""
        # Store node coordinates
        for node in self.graph['nodes']:
            self.node_coords[node['id']] = (node['lat'], node['lon'])
        
        # Store edge information
        for edge in self.graph['edges']:
            self.edge_info[(edge['u'], edge['v'])] = edge
            if not edge.get('oneway', False):
                self.edge_info[(edge['v'], edge['u'])] = edge
    
    def calculate_distance(self, node1: int, node2: int) -> float:
        """Calculate Euclidean distance between two nodes in meters"""
        if node1 not in self.node_coords or node2 not in self.node_coords:
            return float('inf')
        
        lat1, lon1 = self.node_coords[node1]
        lat2, lon2 = self.node_coords[node2]
        
        dlat = (lat2 - lat1) * 111000  # meters per degree latitude
        dlon = (lon2 - lon1) * 111000 * math.cos(math.radians((lat1 + lat2) / 2))
        
        return math.sqrt(dlat**2 + dlon**2)
    
    def estimate_route_time(self, route: List[int]) -> float:
        """Estimate total time for a route using Euclidean distances"""
        if len(route) < 2:
            return 0
        
        total_time = 0
        for i in range(len(route) - 1):
            u, v = route[i], route[i + 1]
            distance = self.calculate_distance(u, v)
            
            # Assume average speed of 10 m/s (36 km/h) for urban delivery
            time_segment = distance / 10.0
            total_time += time_segment
            
        return total_time
    
    def validate_output_structure(self) -> bool:
        """Validate the basic structure of the output JSON"""
        print("\n1. VALIDATING OUTPUT STRUCTURE")
        
        if 'assignments' not in self.output:
            print("❌ Missing 'assignments' field in output")
            return False
        
        if 'metrics' not in self.output:
            print("❌ Missing 'metrics' field in output")
            return False
        
        if 'total_delivery_time_s' not in self.output['metrics']:
            print("❌ Missing 'total_delivery_time_s' in metrics")
            return False
        
        print("✓ Output structure is valid")
        return True
    
    def validate_assignments(self) -> Tuple[bool, Set[int]]:
        """Validate driver assignments and check order coverage"""
        print("\n2. VALIDATING DRIVER ASSIGNMENTS")
        
        all_orders = set(order['order_id'] for order in self.queries['orders'])
        assigned_orders = set()
        valid = True
        
        expected_drivers = self.queries['fleet']['num_delievery_guys']
        actual_drivers = len(self.output['assignments'])
        
        if actual_drivers > expected_drivers:
            print(f"⚠️  More drivers ({actual_drivers}) used than available ({expected_drivers})")
        elif actual_drivers < expected_drivers:
            print(f"⚠️  Fewer drivers ({actual_drivers}) used than available ({expected_drivers})")
        
        for i, assignment in enumerate(self.output['assignments']):
            print(f"\n  Driver {assignment.get('driver_id', i)}:")
            
            # Check required fields
            if 'route' not in assignment:
                print("    ❌ Missing 'route' field")
                valid = False
                continue
            
            if 'order_ids' not in assignment:
                print("    ❌ Missing 'order_ids' field")
                valid = False
                continue
            
            route = assignment['route']
            order_ids = assignment['order_ids']
            
            print(f"    - Route: {len(route)} nodes")
            print(f"    - Orders: {len(order_ids)} orders")
            
            # Check route starts at depot
            depot = self.queries['fleet']['depot_node']
            if route[0] != depot:
                print(f"    ❌ Route does not start at depot node {depot}")
                valid = False
            
            # Validate each order in this assignment
            for order_id in order_ids:
                if order_id in assigned_orders:
                    print(f"    ❌ Order {order_id} assigned to multiple drivers")
                    valid = False
                assigned_orders.add(order_id)
                
                # Find the order details
                order = next((o for o in self.queries['orders'] if o['order_id'] == order_id), None)
                if not order:
                    print(f"    ❌ Order {order_id} not found in queries")
                    valid = False
                    continue
                
                # Check pickup and dropoff are in route
                pickup = order['pickup']
                dropoff = order['dropoff']
                
                if pickup not in route:
                    print(f"    ❌ Order {order_id} pickup node {pickup} not in route")
                    valid = False
                
                if dropoff not in route:
                    print(f"    ❌ Order {order_id} dropoff node {dropoff} not in route")
                    valid = False
                
                # Check pickup comes before dropoff
                if pickup in route and dropoff in route:
                    pickup_index = route.index(pickup)
                    dropoff_index = route.index(dropoff)
                    
                    if pickup_index >= dropoff_index:
                        print(f"    ❌ Order {order_id}: pickup after dropoff (pickup at {pickup_index}, dropoff at {dropoff_index})")
                        valid = False
                    else:
                        print(f"    ✓ Order {order_id}: pickup → dropoff valid")
        
        # Check if all orders are assigned
        unassigned_orders = all_orders - assigned_orders
        if unassigned_orders:
            print(f"\n❌ {len(unassigned_orders)} unassigned orders: {sorted(unassigned_orders)}")
            valid = False
        else:
            print(f"\n✓ All {len(all_orders)} orders are assigned")
        
        return valid, assigned_orders
    
    def validate_metrics(self) -> bool:
        """Validate the computed metrics"""
        print("\n3. VALIDATING METRICS")
        
        reported_total_time = self.output['metrics']['total_delivery_time_s']
        
        # Calculate estimated total delivery time
        estimated_total_time = 0
        for assignment in self.output['assignments']:
            route_time = self.estimate_route_time(assignment['route'])
            estimated_total_time += route_time
        
        print(f"Reported total time: {reported_total_time:.2f}s")
        print(f"Estimated total time: {estimated_total_time:.2f}s")
        
        # Check if reported time is reasonable (within 50% of estimate)
        if reported_total_time <= 0:
            print("❌ Total delivery time should be positive")
            return False
        
        ratio = reported_total_time / estimated_total_time if estimated_total_time > 0 else float('inf')
        if ratio < 0.5 or ratio > 2.0:
            print(f"⚠️  Reported time seems unusual (ratio: {ratio:.2f})")
        else:
            print("✓ Total delivery time seems reasonable")
        
        return True
    
    def validate_node_existence(self) -> bool:
        """Check that all nodes in routes exist in the graph"""
        print("\n4. VALIDATING NODE EXISTENCE")
        
        graph_node_ids = set(node['id'] for node in self.graph['nodes'])
        valid = True
        
        for i, assignment in enumerate(self.output['assignments']):
            for node_id in assignment['route']:
                if node_id not in graph_node_ids:
                    print(f"❌ Node {node_id} in driver {i}'s route does not exist in graph")
                    valid = False
        
        if valid:
            print("✓ All nodes in routes exist in graph")
        
        return valid
    
    def analyze_solution_quality(self):
        """Provide analysis of solution quality"""
        print("\n5. SOLUTION QUALITY ANALYSIS")
        
        total_orders = len(self.queries['orders'])
        num_drivers = len(self.output['assignments'])
        
        # Calculate orders per driver
        orders_per_driver = []
        route_lengths = []
        
        for assignment in self.output['assignments']:
            orders_per_driver.append(len(assignment['order_ids']))
            route_lengths.append(len(assignment['route']))
        
        avg_orders_per_driver = sum(orders_per_driver) / num_drivers
        avg_route_length = sum(route_lengths) / num_drivers
        
        print(f"Total orders: {total_orders}")
        print(f"Number of drivers used: {num_drivers}")
        print(f"Average orders per driver: {avg_orders_per_driver:.2f}")
        print(f"Average route length: {avg_route_length:.2f} nodes")
        
        # Check load balancing
        max_orders = max(orders_per_driver)
        min_orders = min(orders_per_driver)
        
        if max_orders - min_orders > 5:
            print(f"⚠️  Poor load balancing: max {max_orders} orders, min {min_orders} orders")
        else:
            print("✓ Good load balancing between drivers")
        
        # Check for efficient routing
        if avg_route_length > total_orders * 3:
            print("⚠️  Routes might be inefficient (too long)")
        else:
            print("✓ Routes seem efficient")
    
    def validate_all(self) -> bool:
        """Run all validation checks"""
        print("=" * 60)
        print("PHASE 3 OUTPUT VALIDATION")
        print("=" * 60)
        
        if not self.load_files():
            return False
        
        self.build_graph_data()
        
        all_valid = True
        
        # Run all validations
        if not self.validate_output_structure():
            all_valid = False
        
        assignments_valid, assigned_orders = self.validate_assignments()
        if not assignments_valid:
            all_valid = False
        
        if not self.validate_metrics():
            all_valid = False
        
        if not self.validate_node_existence():
            all_valid = False
        
        # Always run quality analysis (doesn't affect validity)
        self.analyze_solution_quality()
        
        print("\n" + "=" * 60)
        if all_valid:
            print("🎉 VALIDATION PASSED - Output is valid!")
            return True
        else:
            print("❌ VALIDATION FAILED - Please fix the issues above")
            return False

def main():
    if len(sys.argv) != 4:
        print("Usage: python validate_phase3_output.py <graph.json> <queries.json> <output.json>")
        print("Example: python validate_phase3_output.py graph.json queries.json output.json")
        sys.exit(1)
    
    graph_file = sys.argv[1]
    query_file = sys.argv[2]
    output_file = sys.argv[3]
    
    validator = Phase3Validator(graph_file, query_file, output_file)
    success = validator.validate_all()
    
    sys.exit(0 if success else 1)

if __name__ == "__main__":
    main()