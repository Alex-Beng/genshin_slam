#ifndef SLAM_POSE_GRAPH_2D_H
#define SLAM_POSE_GRAPH_2D_H

#include "slam/types.h"
#include <string>
#include <vector>

namespace slam {

struct PoseGraph2DEdge {
    int from = -1;
    int to = -1;
    SE2 measurement;
    Matrix3 info = Matrix3::Identity();
};

struct PoseGraph2DOptions {
    int max_iterations = 50;
    bool verbose = false;
};

struct PoseGraph2DSummary {
    bool usable = false;
    int iterations = 0;
    double initial_cost = 0.0;
    double final_cost = 0.0;
    std::string termination_type;
    std::string message;
};

class PoseGraph2D {
public:
    PoseGraph2D();

    int addNode(const SE2& T_init);
    void addEdge(int from, int to, const SE2& measurement,
                 const Matrix3& info = Matrix3::Identity());
    void setNodeConstant(int idx, bool constant = true);

    bool optimize(const PoseGraph2DOptions& options = {});

    int numNodes() const { return (int)nodes_.size(); }
    int numEdges() const { return (int)edges_.size(); }
    const SE2& getNode(int idx) const { return nodes_[idx]; }
    void setNode(int idx, const SE2& pose);
    double getChi2() const;
    const PoseGraph2DSummary& lastSummary() const { return last_summary_; }

private:
    std::vector<SE2> nodes_;
    std::vector<bool> constant_;
    std::vector<PoseGraph2DEdge> edges_;
    PoseGraph2DSummary last_summary_;
};

} // namespace slam

#endif // SLAM_POSE_GRAPH_2D_H
