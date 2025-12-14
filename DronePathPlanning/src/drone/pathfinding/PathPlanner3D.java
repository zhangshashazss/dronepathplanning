package drone.pathfinding;
import java.util.*;

public class PathPlanner3D {
    // 方向数组：26个方向（包括对角线
    private static final int[][] DIRECTIONS_26 = {
        {1, 0, 0}, {-1, 0, 0}, {0, 1, 0}, {0, -1, 0}, {0, 0, 1}, {0, 0, -1},
        {1, 1, 0}, {1, -1, 0}, {-1, 1, 0}, {-1, -1, 0},
        {1, 0, 1}, {1, 0, -1}, {-1, 0, 1}, {-1, 0, -1},
        {0, 1, 1}, {0, 1, -1}, {0, -1, 1}, {0, -1, -1},
        {1, 1, 1}, {1, 1, -1}, {1, -1, 1}, {1, -1, -1},
        {-1, 1, 1}, {-1, 1, -1}, {-1, -1, 1}, {-1, -1, -1}
    };
    
    // 6个基本方向 上、下、左、右、前、后
    private static final int[][] DIRECTIONS_6 = {
        {1, 0, 0}, {-1, 0, 0}, {0, 1, 0}, {0, -1, 0}, {0, 0, 1}, {0, 0, -1}
    };
    
    // 障碍物地图
    private boolean[][][] obstacleMap;
    private int width, height, depth;
    
    // 启发式函数类型枚举
    public enum HeuristicType {
        EUCLIDEAN,  // 欧几里得距离
        MANHATTAN,  // 曼哈顿距离
        DIAGONAL    // 对角线距离（切比雪夫距离）
    }
    
    public PathPlanner3D(int width, int height, int depth) {
        this.width = width;
        this.height = height;
        this.depth = depth;
        this.obstacleMap = new boolean[width][height][depth];
    }
    
    public void setObstacle(int x, int y, int z) {
        if (isInBounds(x, y, z)) {
            obstacleMap[x][y][z] = true;
        }
    }
    
    public void clearObstacle(int x, int y, int z) {
        if (isInBounds(x, y, z)) {
            obstacleMap[x][y][z] = false;
        }
    }
    
    private boolean isInBounds(int x, int y, int z) {
        return x >= 0 && x < width && y >= 0 && y < height && z >= 0 && z < depth;
    }
    
    private boolean isPassable(Point3D point) {
        return isInBounds(point.x, point.y, point.z) && !obstacleMap[point.x][point.y][point.z];
    }
    
    private double euclideanHeuristic(Point3D a, Point3D b) {
        return Math.sqrt(
            Math.pow(a.x - b.x, 2) + 
            Math.pow(a.y - b.y, 2) + 
            Math.pow(a.z - b.z, 2)
        );
    }

    private double manhattanHeuristic(Point3D a, Point3D b) {
        return Math.abs(a.x - b.x) + Math.abs(a.y - b.y) + Math.abs(a.z - b.z);
    }

    private double diagonalHeuristic(Point3D a, Point3D b) {
        int dx = Math.abs(a.x - b.x);
        int dy = Math.abs(a.y - b.y);
        int dz = Math.abs(a.z - b.z);
        
        return Math.max(dx, Math.max(dy, dz));
    }
    
    private double getCost(Point3D current, Point3D neighbor, int[] direction) {
        double baseCost = 1.0;
        
        // 对角线移动成本更高（√3 ≈ 1.732）
        if (Math.abs(direction[0]) + Math.abs(direction[1]) + Math.abs(direction[2]) > 1) {
            baseCost = Math.sqrt(3);
        }
        
        return baseCost;
    }
    
    private double calculateHeuristic(Point3D from, Point3D to, HeuristicType type) {
        switch (type) {
            case EUCLIDEAN:
                return euclideanHeuristic(from, to);
            case MANHATTAN:
                return manhattanHeuristic(from, to);
            case DIAGONAL:
                return diagonalHeuristic(from, to);
            default:
                return euclideanHeuristic(from, to);
        }
    }
    
    public List<Point3D> findPath(Point3D start, Point3D goal, 
                                  HeuristicType heuristicType, 
                                  boolean use26Directions) {
        // 验证输入
        if (!isPassable(start) || !isPassable(goal)) {
            System.out.println("起点或终点不可通过！");
            return Collections.emptyList();
        }
        
        // 选择方向
        int[][] directions = use26Directions ? DIRECTIONS_26 : DIRECTIONS_6;
        
        // 初始化数据结构
        PriorityQueue<Node> openSet = new PriorityQueue<>();
        Map<Point3D, Node> allNodes = new HashMap<>();
        
        // 创建起点节点
        Node startNode = new Node(start);
        startNode.g = 0;
        startNode.h = calculateHeuristic(start, goal, heuristicType);
        startNode.f = startNode.g + startNode.h;
        
        openSet.add(startNode);
        allNodes.put(start, startNode);
        
        while (!openSet.isEmpty()) {
            Node current = openSet.poll();
            
            // 到达目标点
            if (current.position.equals(goal)) {
                return reconstructPath(current);
            }
            
            // 检查所有可能的方向
            for (int[] dir : directions) {
                Point3D neighborPos = new Point3D(
                    current.position.x + dir[0],
                    current.position.y + dir[1],
                    current.position.z + dir[2]
                );
                
                // 检查邻居是否可通过
                if (!isPassable(neighborPos)) {
                    continue;
                }
                
                // 获取或创建邻居节点
                Node neighbor = allNodes.get(neighborPos);
                if (neighbor == null) {
                    neighbor = new Node(neighborPos);
                    allNodes.put(neighborPos, neighbor);
                }
                
                // 计算新的g值
                double tentativeG = current.g + getCost(current.position, neighborPos, dir);
                
                // 如果找到更优路径
                if (tentativeG < neighbor.g) {
                    neighbor.parent = current;
                    neighbor.g = tentativeG;
                    neighbor.h = calculateHeuristic(neighborPos, goal, heuristicType);
                    neighbor.f = neighbor.g + neighbor.h;
                    
                    // 如果节点不在开放列表中，加入
                    if (!openSet.contains(neighbor)) {
                        openSet.add(neighbor);
                    }
                }
            }
        }
        
        // 没有找到路径
        System.out.println("未找到可行路径！");
        return Collections.emptyList();
    }
    
    private List<Point3D> reconstructPath(Node goalNode) {
        List<Point3D> path = new ArrayList<>();
        Node current = goalNode;
        
        while (current != null) {
            path.add(0, current.position);  // 添加到开头
            current = current.parent;
        }
        
        return path;
    }
    
    public List<Point3D> smoothPath(List<Point3D> path) {
        if (path.size() < 3) {
            return path;
        }
        
        List<Point3D> smoothed = new ArrayList<>();
        smoothed.add(path.get(0));
        
        for (int i = 1; i < path.size() - 1; i++) {
            Point3D prev = smoothed.get(smoothed.size() - 1);
            Point3D current = path.get(i);
            Point3D next = path.get(i + 1);
            
            // 检查直线是否可通过
            if (!canSee(prev, next)) {
                smoothed.add(current);
            }
        }
        
        smoothed.add(path.get(path.size() - 1));
        return smoothed;
    }
    
    private boolean canSee(Point3D a, Point3D b) {
        // 简单的线性插值检查
        int dx = Math.abs(b.x - a.x);
        int dy = Math.abs(b.y - a.y);
        int dz = Math.abs(b.z - a.z);
        
        int steps = Math.max(dx, Math.max(dy, dz));
        
        for (int i = 0; i <= steps; i++) {
            double t = (double) i / steps;
            int x = (int) Math.round(a.x + (b.x - a.x) * t);
            int y = (int) Math.round(a.y + (b.y - a.y) * t);
            int z = (int) Math.round(a.z + (b.z - a.z) * t);
            
            if (!isPassable(new Point3D(x, y, z))) {
                return false;
            }
        }
        
        return true;
    }

    public static double calculatePathDistance(List<Point3D> path) {
        double distance = 0;
        for (int i = 0; i < path.size() - 1; i++) {
            Point3D a = path.get(i);
            Point3D b = path.get(i + 1);
            distance += a.distanceTo(b);
        }
        return distance;
    }

    public static void printPath(List<Point3D> path) {
        System.out.println("路径长度: " + path.size());
        System.out.println("路径总距离: " + String.format("%.2f", calculatePathDistance(path)));
        System.out.println("路径点:");
        for (int i = 0; i < path.size(); i++) {
            System.out.println("  " + (i + 1) + ": " + path.get(i));
        }
    }
}