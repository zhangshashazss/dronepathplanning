package drone.pathfinding;

public class Node implements Comparable<Node> {
    public Point3D position;
    public Node parent;
    public double g;  // 从起点到当前节点的实际代价
    public double h;  // 启发式代价（到目标的估计代价）
    public double f;  // 总代价 f = g + h
    
    public Node(Point3D position) {
        this.position = position;
        this.g = Double.MAX_VALUE;
        this.h = 0;
        this.f = Double.MAX_VALUE;
        this.parent = null;
    }

    @Override
    public int compareTo(Node other) {
        return Double.compare(this.f, other.f);
    }
    
    public void updateCosts(double newG, double newH) {
        this.g = newG;
        this.h = newH;
        this.f = newG + newH;
    }
    
    @Override
    public String toString() {
        return "Node[pos=" + position + ", g=" + String.format("%.2f", g) + 
               ", h=" + String.format("%.2f", h) + ", f=" + String.format("%.2f", f) + "]";
    }
}