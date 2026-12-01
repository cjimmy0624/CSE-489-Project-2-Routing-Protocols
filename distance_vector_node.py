from simulator.node import Node
import json
MAX_COST = 50

class Distance_Vector_Node(Node):

    def __init__(self, id):
        super().__init__(id)
        # Add your own instance variables here if needed.
        self.link_costs = {}
        self.neighbor_vectors = {}
        self.distance_vector = {}
        self.next_hops = {}

    def __str__(self):
        # Return a human-readable string describing this node's current state
        # (e.g., routing table, distance vector). Used for debugging output.
        return f"Node {self.id}"

    def recompute(self): # Bellman-Ford Variant
        distances = set()
        distances.add(self.id)
        distances.update(self.link_costs)
        for vector in self.neighbor_vectors.values():
            distances.update(vector)

        new_vector = {}
        new_next_hops = {}

        for distance in distances:
            if distance ==self.id:
                new_vector[distance] = 0
                continue

            best_distance = float('inf')
            best_hop = None
            for vector,link_cost in self.link_costs.items():
                if vector == distance:
                    link = link_cost
                else:
                    link = link_cost + self.neighbor_vectors.get(vector,{}).get(distance,float('inf'))
                if link < best_distance:
                    best_distance = link
                    best_hop = vector
            if best_distance < MAX_COST:
                new_vector[distance] = best_distance
                new_next_hops[distance] = best_hop

        changed = new_vector != self.distance_vector
        self.distance_vector = new_vector
        self.next_hops = new_next_hops
        return changed

    def link_has_been_updated(self, neighbor, latency):
        """
        Called by the simulator whenever a direct link to a neighbor changes.

        Parameters:
            neighbor (int): The ID of the neighboring node.
            latency (int): The new latency (cost) of the link.
                           A value of -1 means the link has been deleted.

        You should update your local link information, recompute your distance
        vector using the Bellman-Ford equation, and send updated routing
        messages to your neighbors if your distance vector has changed.
        """
        is_new = neighbor not in self.link_costs
        if latency == -1:
            self.neighbor_vectors.pop(neighbor,None)
            self.link_costs.pop(neighbor,None)
        else:
            self.link_costs[neighbor] = latency 
        changed = self.recompute()

        if changed or is_new:
            message = json.dumps([self.id,self.distance_vector])
            self.send_to_neighbors(message)



    def process_incoming_routing_message(self, m):
        """
        Called by the simulator when a routing message arrives from a neighbor.

        Parameters:
            m (str): The message string sent by a neighboring node.
                     You decide the format — it must match what you send.

        You should parse the message, update your knowledge of the neighbor's
        distance vector, recompute your own distance vector, and propagate
        updates to your neighbors if anything changed.
        """
        sender,vector = json.loads(m)
        if sender not in self.link_costs:
            return
        vector = {int(k): v for k, v in vector.items()}
        self.neighbor_vectors[sender] = vector
        changed = self.recompute()
        if changed:
            message = json.dumps([self.id,self.distance_vector])
            self.send_to_neighbors(message)

    def get_next_hop(self, destination):
        """
        Called by the simulator to look up the next hop for a destination.

        Parameters:
            destination (int): The ID of the destination node.

        Returns:
            int: The ID of the neighboring node to forward to, or -1 if the
                 destination is unreachable.
        """
        return self.next_hops.get(destination, -1)
