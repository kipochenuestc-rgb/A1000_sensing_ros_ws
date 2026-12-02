#include <queue>
#include <numeric>

class MovingAverageFilter {
private:
    std::queue<float> window;
    const int windowSize;
    float sum;
    
public:
    MovingAverageFilter(int size) : windowSize(size), sum(0) {}
    
    float filter(float velocity) {
        window.push(velocity);
        sum += velocity;
        
        if (window.size() > windowSize) {
            sum -= window.front();
            window.pop();
        }
        
        return sum / window.size();
    }
    
    void reset() {
        while (!window.empty()) window.pop();
        sum = 0;
    }
};