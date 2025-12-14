package drone.pathfinding;
import java.util.Objects;

public class Point3D {
    public int x, y, z;
    
    public Point3D(int x, int y, int z) {
        this.x = x;
        this.y = y;
        this.z = z;
    }
    
    @Override
    public boolean equals(Object obj) {
        if (this == obj) return true;
        if (obj == null || getClass() != obj.getClass()) return false;
        Point3D point = (Point3D) obj;
        return x == point.x && y == point.y && z == point.z;
    }
    
    @Override
    public int hashCode() {
        return Objects.hash(x, y, z);
    }
    
    @Override
    public String toString() {
        return "(" + x + ", " + y + ", " + z + ")";
    }
    
    public double distanceTo(Point3D other) {
        return Math.sqrt(
            Math.pow(this.x - other.x, 2) + 
            Math.pow(this.y - other.y, 2) + 
            Math.pow(this.z - other.z, 2)
        );
    }
    
    public int manhattanDistanceTo(Point3D other) {
        return Math.abs(this.x - other.x) + 
               Math.abs(this.y - other.y) + 
               Math.abs(this.z - other.z);
    }
}