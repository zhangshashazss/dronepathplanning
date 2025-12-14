package drone.pathfinding;
import java.util.*;

public class Main {
    
    public static void main(String[] args) {
        System.out.println("无人机三维路径规划演示\n");
        
        // 创建100x100x50的三维空间
        PathPlanner3D planner = new PathPlanner3D(100, 100, 50);
        
        // 设置一些随机障碍物
        Random random = new Random(42);
        for (int i = 0; i < 500; i++) {
            int x = random.nextInt(100);
            int y = random.nextInt(100);
            int z = random.nextInt(50);
            planner.setObstacle(x, y, z);
        }
        
        // 设置墙体障碍物，留下一个通道
        for (int x = 20; x < 80; x++) {
            for (int y = 20; y < 80; y++) {
                planner.setObstacle(x, y, 25);  // 在z=25处设置一个障碍平面
            }
        }
        
        // 在墙中间开一个门
        for (int x = 45; x < 55; x++) {
            for (int y = 45; y < 55; y++) {
                planner.clearObstacle(x, y, 25);
            }
        }
        
        // 定义起点和终点
        Point3D start = new Point3D(10, 10, 10);
        Point3D goal = new Point3D(90, 90, 40);
        
        System.out.println("开始规划路径...");
        System.out.println("起点: " + start);
        System.out.println("终点: " + goal);
        System.out.println();
        
        // 测试1：使用欧几里得距离和26方向
        System.out.println("测试1 - 使用欧几里得距离和26方向:");
        List<Point3D> path1 = planner.findPath(
            start, goal, 
            PathPlanner3D.HeuristicType.EUCLIDEAN, 
            true
        );
        
        if (!path1.isEmpty()) {
            PathPlanner3D.printPath(path1);
            
            System.out.println("\n平滑后的路径:");
            List<Point3D> smoothedPath1 = planner.smoothPath(path1);
            PathPlanner3D.printPath(smoothedPath1);
        } else {
            System.out.println("未找到路径！");
        }
        
        System.out.println("\n--------------------------------\n");
        
        // 测试2：使用曼哈顿距离和6方向
        System.out.println("测试2 - 使用曼哈顿距离和6方向:");
        List<Point3D> path2 = planner.findPath(
            start, goal, 
            PathPlanner3D.HeuristicType.MANHATTAN, 
            false
        );
        
        if (!path2.isEmpty()) {
            PathPlanner3D.printPath(path2);
        } else {
            System.out.println("未找到路径！");
        }
        
        System.out.println("\n--------------------------------\n");
        
        // 测试3：使用对角线距离和26方向
        System.out.println("测试3 - 使用对角线距离和26方向:");
        List<Point3D> path3 = planner.findPath(
            start, goal, 
            PathPlanner3D.HeuristicType.DIAGONAL, 
            true
        );
        
        if (!path3.isEmpty()) {
            PathPlanner3D.printPath(path3);
        } else {
            System.out.println("未找到路径！");
        }
        
        // 性能测试
        testPerformance(planner, start, goal);
    }
    
    private static void testPerformance(PathPlanner3D planner, Point3D start, Point3D goal) {
        System.out.println("\n————");
        System.out.println("性能测试:");
        
        // 测试规划时间
        long startTime = System.currentTimeMillis();
        List<Point3D> path = planner.findPath(start, goal, 
            PathPlanner3D.HeuristicType.EUCLIDEAN, true);
        long endTime = System.currentTimeMillis();
        
        System.out.println("规划时间: " + (endTime - startTime) + "ms");
        System.out.println("路径点数: " + path.size());
        
        // 内存使用估算
        Runtime runtime = Runtime.getRuntime();
        runtime.gc();
        long memoryUsed = runtime.totalMemory() - runtime.freeMemory();
        System.out.println("内存使用: " + memoryUsed / 1024 + "KB");
        
        // 比较不同启发函数的性能
        System.out.println("\n不同启发函数比较:");
        System.out.println("启发函数\t\t时间(ms)\t路径长度\t路径距离");
        
        for (PathPlanner3D.HeuristicType type : PathPlanner3D.HeuristicType.values()) {
            startTime = System.currentTimeMillis();
            List<Point3D> testPath = planner.findPath(start, goal, type, true);
            endTime = System.currentTimeMillis();
            
            if (!testPath.isEmpty()) {
                double distance = PathPlanner3D.calculatePathDistance(testPath);
                System.out.println(type + "\t\t" + (endTime - startTime) + "ms\t\t" + 
                    testPath.size() + "\t\t" + String.format("%.2f", distance));
            }
        }
    }
}