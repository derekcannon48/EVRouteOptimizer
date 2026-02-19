/***********************************************
************CSCI-311-PROJECT-3-V-1011***********
************************************************
*******CODE-CHECKER-STARTING-ALIGNMENT**********
************************************************
*************CONTROL-NUMBER-XA-73***************
************************************************
**REPORT-GENERATION-MODE-AUTO_SYNC-EXCEPTION-2**
************************************************
*****************DATETIME-SYS*******************
************************************************/

//G1_EXCEPTION: Only produce your code as directed in Section A, B, C, and D1_EXCEPTION.
//G2_EXCEPTION: Do not write anything at the other places in this file.
//D1_EXCEPTION: Put you names here (on this line): Derek G Cannon

/***********************************************
*************SECTION-A-HEADERS******************
************************************************/
//SECTION_A_START: put your header files here using the include directive.
//G3_EXCEPTION: You can also declare using standard namespace if you like, but do not use any global variable or method.
#include <vector>
#include <memory>
#include <iostream>
#include <climits>

//SECTION_A_END: Section A ends here. 
/***********************************************
*************SECTION-A-HEADERS-END**************
************************************************/

/***********************************************
*************SECTION-B-CLASSES******************
************************************************/
//SECTION_B_START: put all your classes definitions here.
class Node {
public:
    int id;                                     //node identifier
    bool isStation;                             //for determining if a node is a charging station 
    int distance;                               //for holding distance from start node
    int charge;                                 //current charge on the vehicle
    int nodesVisited;                           //number of nodes visited to reach this node
    std::vector<std::shared_ptr<Node>> path;    //path taken to reach this node
    std::vector<std::pair<std::shared_ptr<Node>, int>> neighbors;//adjacent nodes with weight of corresponding edge

    Node(int i, bool isCS) : id(i), isStation(isCS), distance(INT_MAX), //node class constructor
        charge(0), nodesVisited(0), path(), neighbors() {}
};

class Graph {
public:
    std::vector<std::shared_ptr<Node>> nodes;                       //vector for holding graph's nodes

    Graph() : nodes() {}                                            //default constructor

    int shortestPath(std::vector<std::shared_ptr<Node>> v) {        //function for determining index in v with smallest distance value
        int shortest = 0;                                           //abitrary vector index

        for (int i = 0; i < v.size(); ++i) {                        //iterate through all elements of v
            if (v[i]->distance < v[shortest]->distance) shortest = i;//set shortest to i if distance of element at i is less than that of distance of element at shortest
        }
        return shortest;                                            //after all iterations shortest should have index of element with shortest distance
    }

    //updates neighbor infor after relaxing an edge
    void update(std::shared_ptr<Node> n, std::shared_ptr<Node> neigh, int d, int max) {     
        neigh->distance = n->distance + d;          //updates neighbor distance with distance from current node        
        neigh->path = n->path;                      //set neighbors path to current node's path
        neigh->path.push_back(n);                   //append current node to neighbor's path
        neigh->nodesVisited += 1;                   //increase the nodes visited by one
        if (neigh->isStation) neigh->charge = max;  //if the neighbor node is a station, give the car a full charge
        else neigh->charge = n->charge - d;         //if the neighbor node is not a station, subtract the distance from current charge
    }

    //modified dijkstra algorithm
    void Dijkstra(int start, int finish, int initC, int maxC) {
        int j = 0; //for saving the index of the start node

        for (int i = 0; i < nodes.size(); ++i) {
            nodes[i]->distance = INT_MAX;   //resetting all nodes to default values
            nodes[i]->charge = 0;
            nodes[i]->nodesVisited = 0;
            nodes[i]->path.clear();

            if (nodes[i]->id == start) {                            //if a node is the start node
                j = i;                                              //save the start index
                nodes[i]->distance = 0;                             //set start node distance to 0
                if (nodes[i]->isStation) nodes[i]->charge = maxC;   //give the car full charge if the start node is a station
                else nodes[i]->charge = initC;                      //otherwise give the car the initial charge
                nodes[i]->nodesVisited = 1;                         //start node is first visited
            }
            
        }

        std::vector<std::shared_ptr<Node>> v;                       //creating a priority list of nodes
        v.push_back(nodes[j]);                                      //inserting start node

        while (!v.empty()) {                                        //loop while there are nodes in the list
            int k = shortestPath(v);                                //obtaining index of node with shortest distance
            std::shared_ptr<Node> n = v[k];                         //retrieving that node with shortest distance
            v.erase(v.begin() + k);                                 //remove that node from the list using distance from the beginning of list

            for (int i = 0; i < n->neighbors.size(); ++i) {                     //iterate through all neighbors of current node
                std::shared_ptr<Node> neigh = n->neighbors[i].first;            //obtains neighbor node to n
                int edgeDist = n->neighbors[i].second;                          //obtains distance from n to its neighbor

                if (neigh->distance > n->distance + edgeDist && edgeDist <= n->charge) {        //if a shorter path is found and the vehicle has enough charge to travel the edge
                    v.push_back(neigh);                                                         //add neighbor to list and update values
                    update(n, neigh, edgeDist, maxC);
                } else if (neigh->id != finish && neigh->nodesVisited > 0 && (neigh->charge < n->charge - edgeDist && edgeDist <= n->charge)) { //better charge state, but not shorter distance
                    v.push_back(neigh);
                    update(n, neigh, edgeDist, maxC);
                }
            }            
        }
    }
};

bool verifyPath(Graph G, std::vector<int> path, int i, int c) {
    
    int remaining;                                      //tracks the remaining charge
    std::shared_ptr<Node> startN = G.nodes[path[0]];    //obtain starting node

    if (startN->isStation) remaining = c;               //if the start node is a station, start with full charge
    else remaining = i;                                 //otherwise, car gets initial charge

    for (int i = 0; i + 1 < path.size(); ++i) {         //iterate through each pair of consecutive nodes in the path
        int n1_id = path[i];                            //current node
        int n2_id = path[i + 1];                        //node we want to travel to

        std::shared_ptr<Node> n1 = G.nodes[n1_id];      //obtain actual node 1

        bool foundE = false;                            //for determining if an edge exists
        int d = 0;                                      //for holding distance of an edge

        for (auto &n : n1->neighbors) {                 //iterating through all neighbors of node 1
            if (n.first->id == n2_id) {                 //if a neighbor has the id of node we want to reach
                foundE = true;                          //confirm that an edge exists
                d = n.second;                           //store the cost of the edge
                break;                                  //exit loop
            }
        }

        if (!foundE) return false;                      //if no edge found, path is invalid
        if (d > remaining || d > c) return false;       //if the edge requires more charge than allowed or more than the max, path is invalid
        
        remaining -= d;                                 //consumer charge from travel
        std::shared_ptr<Node> n2 = G.nodes[n2_id];      //obtain the node traveled to
        
        if (n2->isStation) remaining = c;               //if node 2 is a station, give car max charge
    }
    return true;                                        //if all edges are valid and constraints are satisfied, the path is valid
}

//SECTION_B_END: Section B ends here. 
/***********************************************
*************SECTION-B-CLASSES-END**************
************************************************/


/***********************************************
*************SECTION-C-MAIN-FUNCTION************
************************************************/
//SECTION_C_START: write your main function here.

int main() {
    int numNodes, numEdges, maxDistance, chargeRange, startNode, endNode;           //variables for storing general data from input files
    int nodeID; bool isStation;                                                     //variables for node data: id and station
    Graph G;                                                                        //creating graph object

    std::cin >> numNodes >> numEdges >> maxDistance >> chargeRange >> startNode >> endNode; //read in the top line of the in file 

    for (int i = 0; i < numNodes; ++i) {                                            //read in all node data and add to nodes list
        std::cin >> nodeID >> isStation;
        G.nodes.push_back(std::shared_ptr<Node>(new Node(nodeID, isStation)));
    }

    int n1_id, n2_id, distance; //variables for storing the edge data

    for (int i = 0; i < numEdges; ++i) {    //reads in all edge data from the file
        std::cin >> n1_id >> n2_id >> distance;
        G.nodes[n1_id]->neighbors.push_back(std::make_pair(G.nodes[n2_id], distance)); //adds node2 with distance to node1's neighbor list then vise versa
        G.nodes[n2_id]->neighbors.push_back(std::make_pair(G.nodes[n1_id], distance)); //this works because graph is undirected
    }

    G.Dijkstra(startNode, endNode, chargeRange, maxDistance); //dijkstra function call

    std::vector<std::shared_ptr<Node>> path = G.nodes[endNode]->path; //retrieve the stored path from the dijkstra algorithm

    if (path.empty()) { //if the path list is empty, no valid route was found
        std::cout << "No suitable path from " << startNode << " to " << endNode << " exists" << std::endl;
    } else {                        //a path was found
        std::vector<int> ids;
        for (auto &p : path) {      //obtain all ids of the nodes stored in path
            ids.push_back(p->id);
        }

        ids.push_back(endNode);     //append end node id to id list

        if (verifyPath(G, ids, chargeRange, maxDistance)) { //if the path is valid, perform specified output operation
            std::cout << "Verify Path: 1" << std::endl;
            std::cout << G.nodes[endNode]->distance << ": " << startNode << " ";

            for (int i = 1; i < path.size(); ++i) {         //prints the ids of station nodes in the path from start node to finish node
                if (path[i]->isStation) std::cout << path[i]->id << " ";
            }

            std::cout << endNode << " " << std::endl;
        } else { //if verify path failed, even if dijkstra found a path, it does not mee charging constraints
            std::cout << "No suitable path from " << startNode << " to " << endNode << " exists" << std::endl;
        }
    }

    return 0;
}

//SECTION_C_END: Section C ends here. 
/***********************************************
************SECTION-C-MAIN-FUNCTION-END*********
************************************************/

/***********************************************
**************PLAGIARISM-RTNG-PRTCL-C***********
****************GEN-AI-RTNG-PRTCL-K*************
*********LOOP-CS_SEC-CS_CHR-STU_R_R_RFR*********
*****************DICT-A-ENTRY-1011**************
***************ORI-KTIAN@CSUCHICO.EDU***********
************************************************/

/***********************************************
*********CODE-CHECKER-ENDING-ALIGNMENT**********
************************************************/