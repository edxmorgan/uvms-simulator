// Copyright 2023, Evan Palmer
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:

// The above copyright notice and this permission notice shall be included in
// all copies or substantial portions of the Software.

// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL
// THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
// THE SOFTWARE.

#pragma once
#ifndef ROS2_CONTROL_BLUE_REACH_5__SERIAL_CLIENT_HPP_
#define ROS2_CONTROL_BLUE_REACH_5__SERIAL_CLIENT_HPP_

#include <atomic>
#include <functional>
#include <mutex>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

#include "ros2_control_blue_reach_5/packet.hpp"
#include "ros2_control_blue_reach_5/serial_trace.hpp"
#include "ros2_control_blue_reach_5/packet_id.hpp"

namespace alpha::driver
{

class SerialClient
{
public:
  ~SerialClient();
  /**
   * @brief Attempt to establish a connection with the Alpha manipulator.
   *
   * @note This configures the serial port for R/W operation at a baudrate of 115200.
   *
   * @param device The full path to the serial device file (e.g., /dev/ttyUSB0).
   * @param polling_timeout_ms The timeout (ms) between serial port reads--used for VTIME.
   */
  void connect(const std::string & device, int polling_timeout_ms = 500);

  /**
   * @brief Shutdown the serial client.
   */
  void disconnect();

  /**
   * @brief Send a packet over the serial connection.
   *
   * @note This method performs packet encoding. It is not necessary to encode the data before
   * calling this method.
   *
   * @param packet The message to send to the Reach Alpha manipulator.
   * @return True if the packet was sent successfully, false otherwise.
   */
  bool send(const Packet & packet) const;

  /**
   * @brief Register a new callback function for a specified packet type.
   *
   * @param packet_type The type of packet that the callback should be registered to.
   * @param callback The function that should be executed when a message of a given type is
   * received.
   */
  void registerCallback(PacketId packet_type, const std::function<void(Packet)> & callback);

  /**
   * @brief Indicates whether or not the serial client is currently active.
   *
   * @note To be considered 'active' there must be an open serial connection and a worker should be
   * polling the RX.
   *
   * @return True if the serial client is active, false otherwise.
   */
  bool active() const;
  // A failed packet write remains visible until a new connection is established.
  bool write_failed() const { return write_failed_.load(std::memory_order_relaxed); }
  bool read_failed() const { return read_failed_.load(std::memory_order_relaxed); }
  std::string diagnostics() const;
  bool ready_for_periodic_batch() const;

private:
  /**
   * @brief Poll the serial line for incoming data.
   *
   * @note This method is executed by the RX thread. Furthermore, this method is
   * a blocking method that runs indefinitely. The main loop is terminated by
   * the atomic @ref running_ flag.
   */
  void poll();

  /**
   * @brief Map used to store the callback functions for messages.
   *
   * @note Keys should be the ID of a message and the values are the callback functions to execute
   * when a message the respective packet ID is received.
   */
  std::unordered_map<PacketId, std::vector<std::function<void(Packet)>>> callbacks_;
  mutable std::mutex callbacks_mutex_;

  // Serial port poller
  int handle_{-1};
  mutable SerialTrace trace_;
  mutable std::atomic<std::int64_t> last_rx_ns_{0}, last_write_ns_{0}, max_write_ns_{0}, max_tx_lock_wait_ns_{0};
  mutable std::atomic<std::uint64_t> received_bytes_{0}, rejected_frames_{0}, read_errors_{0}, write_errors_{0};
  mutable std::mutex tx_mutex_;
  mutable std::atomic<bool> write_failed_{false};
  mutable std::atomic<bool> read_failed_{false};
  std::atomic<bool> running_{false};
  std::thread rx_worker_;
};

} // namespace ros2_control_blue_reach_5
#endif // ROS2_CONTROL_BLUE_REACH_5__SERIAL_CLIENT_HPP_
