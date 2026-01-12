from __future__ import print_function
from heapq import * 
import math

ACTIONS = [(0,1),(1,0),(0,-1),(-1,0)]

class AI:
    def __init__(self, grid, type):
        self.grid = grid
        self.set_type(type)
        self.set_search()

    def set_type(self, type):
        self.final_cost = 0
        self.type = type

    def set_search(self):
        self.final_cost = 0
        self.grid.reset()
        self.finished = False
        self.failed = False
        self.previous = {}

        # Initialization of algorithms goes here
        if self.type == "dfs":
            self.frontier = [self.grid.start]
            self.explored = []
        elif self.type == "bfs":
            self.frontier = [self.grid.start]
            self.explored = []
        elif self.type == "ucs":
            self.frontier = [(0, self.grid.start)]  # pq cost, n????
            self.explored = set()
        elif self.type == "astar":
            h = math.sqrt((self.grid.start[0] - self.grid.goal[0])**2 + (self.grid.start[1] - self.grid.goal[1])**2)
            self.frontier = [(h, 0, self.grid.start)]  # pq F, G, n????
            self.explored = set()
            

    def get_result(self):
        total_cost = 0
        current = self.grid.goal
        while not current == self.grid.start:
            total_cost += self.grid.nodes[current].cost()
            current = self.previous[current]
            self.grid.nodes[current].color_in_path = True #This turns the color of the node to red
        total_cost += self.grid.nodes[current].cost()
        self.final_cost = total_cost

    def make_step(self):
        if self.type == "dfs":
            self.dfs_step()
        elif self.type == "bfs":
            self.bfs_step()
        elif self.type == "ucs":
            self.ucs_step()
        elif self.type == "astar":
            self.astar_step()

    #DFS: BUGGY, fix it first
    def dfs_step(self):
        if not self.frontier: # frontier empty means everything REASONABLE was explored
            self.failed = True
            self.finished = True
            print("no path")
            return
        current = self.frontier.pop()

        # Finishes search if we've found the goal.
        if current == self.grid.goal:
            self.finished = True
            return
        
        # otherwise mark curren as visited
        # if(self.grid.nodes[current].color_checked != True):
        self.grid.nodes[current].color_frontier = False
        self.grid.nodes[current].color_checked = True

        children = [(current[0]+a[0], current[1]+a[1]) for a in ACTIONS] #get children
        for n in children:
            if n[0] in range(self.grid.row_range) and n[1] in range(self.grid.col_range):
                if not self.grid.nodes[n].puddle and not self.grid.nodes[n].color_checked: #not puddle and not visited
                    self.frontier.append(n)
                    self.previous[n] = current
                    self.grid.nodes[n].color_frontier = True

    #Implement BFS here (Don't forget to implement initialization in set_search function)
    def bfs_step(self):
        if not self.frontier: # frontier empty means everything REASONABLE was explored
            self.failed = True
            self.finished = True
            print("no path")
            return
        
        current = self.frontier.pop(0)

        # Finishes search if we've found the goal.
        if current == self.grid.goal:
            self.finished = True
            return
        
        # otherwise mark curren as visited
        self.grid.nodes[current].color_frontier = False
        self.grid.nodes[current].color_checked = True

        children = [(current[0]+a[0], current[1]+a[1]) for a in ACTIONS] #get children
        for n in children:
            if n[0] in range(self.grid.row_range) and n[1] in range(self.grid.col_range):
                if not self.grid.nodes[n].puddle and not self.grid.nodes[n].color_checked: #not puddle and not visited
                    self.frontier.append(n)
                    self.previous[n] = current # parent
                    self.grid.nodes[n].color_frontier = True
                    self.grid.nodes[n].color_checked = True

    #Implement UCS here (Don't forget to implement initialization in set_search function)
    #Hint: You can use heappop and heappush from the heapq library (imported for you above)
    def ucs_step(self):
        if not self.frontier: # frontier empty means everything REASONABLE was explored applies to UCS
            self.failed = True
            self.finished = True
            print("no path")
            return
        # heappop returns tuple (cost, n) 
        current_cost, current = heappop(self.frontier) # consider the lowest cost first pq handles this hopefully. i hate python tuples 
       
        # otherwise mark curren as visited
        self.grid.nodes[current].color_frontier = False
        self.grid.nodes[current].color_checked = True

        if current == self.grid.goal:
            self.finished = True
            return
        # same children 
        children = [(current[0]+a[0], current[1]+a[1]) for a in ACTIONS] #get children
        for n in children:    
            if n[0] in range(self.grid.row_range) and n[1] in range(self.grid.col_range):
                if not self.grid.nodes[n].puddle and not self.grid.nodes[n].color_checked: #not puddle and not visited
                    new_cost = current_cost + self.grid.nodes[n].cost()
                    heappush(self.frontier, (new_cost, n)) # push next 
                    self.previous[n] = current # parent
                    self.grid.nodes[n].color_frontier = True 
                    self.grid.nodes[n].color_checked = True
        

    #Implement Astar here (Don't forget to implement initialization in set_search function)
    #Hint: You can use heappop and heappush from the heapq library (imported for you above)
    def astar_step(self):
        if not self.frontier:  # frontier empty means everything reasonable was explored
            self.failed = True
            self.finished = True
            print("no path")
            return
        # heappop returns tuple (cost, n) 
        # this was so annoying to figure out i think adhuaishdbuaweb
        current_f, current_g, current = heappop(self.frontier) # gets lowest F in frontier so considers G + H WWWWWW

        if current == self.grid.goal:
            self.finished = True
            return

        # Mark the current node as visited
        self.grid.nodes[current].color_frontier = False
        self.grid.nodes[current].color_checked = True

        #get children
        children = [(current[0] + a[0], current[1] + a[1]) for a in ACTIONS]
        for n in children:
            if n[0] in range(self.grid.row_range) and n[1] in range(self.grid.col_range):
                if not self.grid.nodes[n].puddle and not self.grid.nodes[n].color_checked: # not puddle and not visited
                    # G(n') = G(n) + C(n, n') 
                    new_g = current_g + self.grid.nodes[n].cost()
                    # manhattan cost of H(n') (measured from goal)  
                    # formula from https://www.sciencedirect.com/topics/mathematics/manhattan-distance#:~:text=1)%20Manhattan%20Distance%20%3D%20%7C%20x,they%20are%20easy%20to%20implement.
                    h = math.sqrt((n[0] - self.grid.goal[0])**2 + (n[1] - self.grid.goal[1])**2)
                    # F(n') = G(n') + H(n')
                    new_f = new_g + h

                    ## uhhh do i ubber bound my shi
                    heappush(self.frontier, (new_f, new_g, n))
                    self.previous[n] = current
                    self.grid.nodes[n].color_frontier = True
                    self.grid.nodes[n].color_checked = True
