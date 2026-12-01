from simulator.node import Node
import json

class Distance_Vector_Split_Horizon_Node(Node):

    def __init__(self, id):
        super().__init__(id)
        # Add your own instance variables here if needed.
        self.link_costs = {}            # neighbor : link cost
        self.neighbors_dv = {}          # neighbor : their distance vector
        self.neighbors_seq = {}         # neighbor : most recent sequence number
        self.dv = {}                    
        self.neighbor_hop = {}          # destination : neighbor used to get there
        self.seq = 0 

    def __str__(self):
        # Return a human-readable string describing this node's current state
        # (e.g., routing table, distance vector). Used for debugging output.
        return f"Node {self.id} | dv = {self.dv} | hop = {self.neighbor_hop}"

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

        This node must implement split horizon (with or without poisoned
        reverse) to prevent routing loops: do not advertise a route back to
        the neighbor through which you learned it.
        """
        if latency == -1:
            self.link_costs.pop(neighbor, None)     
            self.neighbors_dv.pop(neighbor, None)
            self.neighbors_seq.pop(neighbor, None)
        else: 
            self.link_costs[neighbor] = latency 

        self.recompute_dv_and_hop() 
        self.broadcast_dv() 

    def process_incoming_routing_message(self, m):
        """
        Called by the simulator when a routing message arrives from a neighbor.

        Parameters:
            m (str): The message string sent by a neighboring node.
                     You decide the format — it must match what you send.

        You should parse the message, update your knowledge of the neighbor's
        distance vector, recompute your own distance vector, and propagate
        updates to your neighbors if anything changed.

        Remember to apply split horizon when sending updates: suppress (or
        poison) routes that were learned from the recipient neighbor.
        """
        msg = json.loads(m)
        src, seq = msg["src"], msg["seq"]

        if src not in self.link_costs:
            return 

        if seq <= self.neighbors_seq.get(src, -1):
            return  

        self.neighbors_seq[src] = seq
        self.neighbors_dv[src] = { int(dest) : link_cost for dest, link_cost in msg["dv"].items() }

        res = self.recompute_dv_and_hop() 
        if res: 
            self.broadcast_dv() 


    def get_next_hop(self, destination):
        """
        Called by the simulator to look up the next hop for a destination.

        Parameters:
            destination (int): The ID of the destination node.

        Returns:
            int: The ID of the neighboring node to forward to, or -1 if the
                 destination is unreachable.
        """
        return self.neighbor_hop.get(destination, -1)

    def recompute_dv_and_hop(self):
        curr_dv = self.dv 
        new_dv = { self.id: 0 } 
        new_neighbor_hop = {}

        for neighbor, link_cost in self.link_costs.items(): 
            new_dv[neighbor] = link_cost 
            new_neighbor_hop[neighbor] = neighbor

        for neighbor, link_cost in self.link_costs.items(): 
            neighbor_dv = self.neighbors_dv.get(neighbor, {})
            for dest, dest_cost in neighbor_dv.items(): 
                if dest == self.id: 
                    continue 

                curr_cost = link_cost + dest_cost
                if curr_cost < new_dv.get(dest, float("inf")): 
                    new_dv[dest] = curr_cost 
                    new_neighbor_hop[dest] = neighbor 

        new_dv = { dest: cost for dest, cost in new_dv.items() if cost != float("inf")}
        new_neighbor_hop = { dest : neighbor for dest, neighbor in new_neighbor_hop.items() if dest in new_dv }

        self.dv = new_dv 
        self.neighbor_hop = new_neighbor_hop

        return new_dv != curr_dv

    def broadcast_dv(self):
        self.seq += 1 
        for neighbor in self.link_costs: 
            dv_copy = {} 
            for dest, link_cost in self.dv.items(): 
                if self.neighbor_hop.get(dest) == neighbor and dest != neighbor: 
                    dv_copy[dest] = float("inf")
                else:
                    dv_copy[dest] = link_cost
            msg = json.dumps({ "src": self.id, "seq": self.seq, "dv": dv_copy })        # Uses JSON as message format
            self.send_to_neighbor(neighbor, msg)
    