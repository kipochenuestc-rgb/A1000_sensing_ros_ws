#pragma once

#include <queue>
#include <mutex>
#include <algorithm>
#include <condition_variable>

// A threadsafe-queue.
template <class T>
class SafeQueue
{
public:
  SafeQueue(int l)
    : MAX_LEN(l)
    , q()
    , m()
    , c()
  {}

  ~SafeQueue(void)
  {}

  // Add an element to the queue.
  void enqueue(T t)
  {
    std::lock_guard<std::mutex> lock(m);
    if (q.size() == MAX_LEN) {
        q.pop();
    }
    q.push(t);
    c.notify_one();
  }

  int size()
  {
    return q.size();
  }

  bool empty()
  {
    return q.size()==0;
  }

  void ResetQueue()
  {
    std::lock_guard<std::mutex> lock(m);
    std::queue<T> empty;
    std::swap(q, empty);
    count = 0;
    c.notify_one();
  }

  // Get the "front"-element.
  // If the queue is empty, wait till a element is avaiable.
  T dequeue(void)
  {
    std::unique_lock<std::mutex> lock(m);
    while(q.empty())
    {
      // release lock as long as the wait and require it afterwards.
      c.wait(lock);
    }
    T val = q.front();
    q.pop();
    count = 0;
    return val;
  }

  T queue_front(void)
  {
    std::unique_lock<std::mutex> lock(m);
    while(q.empty())
    {
      // release lock as long as the wait and require it afterwards.
      c.wait(lock);
    }
    T val = q.front();
    count = 0;
    return val;
  }



private:
  int MAX_LEN;
  std::queue<T> q;
  mutable std::mutex m;
  std::condition_variable c;
  unsigned int count = 0;
};