    // Gazebo camera pixels bypass DDS in this SITL adapter; the output remains
    // a normal exposure-stamped ROS pose with a map identity.
    gz_ = std::make_unique<gz::transport::Node>();
    const auto input = [this](bool left,const gz::msgs::Image &m) {
      if (!m.has_header() || !m.header().has_stamp() || m.width()!=960 || m.height()!=720 ||
          m.step()!=2880 || m.data().size()!=m.step()*m.height()) return;
      auto image=std::make_shared<sensor_msgs::msg::Image>();
      image->header.stamp.sec=m.header().stamp().sec();
      image->header.stamp.nanosec=m.header().stamp().nsec();
      image->width=m.width();image->height=m.height();image->step=m.step();
      if (m.pixel_format_type()==gz::msgs::RGB_INT8) image->encoding="rgb8";
      else if (m.pixel_format_type()==gz::msgs::BGR_INT8) image->encoding="bgr8";
      else return;
      image->data.assign(m.data().begin(),m.data().end());
      std::lock_guard<std::mutex> lock(native_mutex_);
      auto &frames=left?native_left_:native_right_;
      frames.push_back(std::move(image));
      if (frames.size()>4) frames.pop_front();
    };
    const std::string base="/world/rm27_world/model/Drone-Harrier/link/cam_";
    if (!gz_->Subscribe(base+"left_link/sensor/cam_left/image",
          std::function<void(const gz::msgs::Image&)>([input](auto &im){input(true,im);})) ||
        !gz_->Subscribe(base+"right_link/sensor/cam_right/image",
          std::function<void(const gz::msgs::Image&)>([input](auto &im){input(false,im);})))
      throw std::runtime_error("cannot subscribe to the candidate camera pair");
    native_timer_ = create_wall_timer(std::chrono::milliseconds(3),[this](){
      decltype(native_left_) left, right;
      {
        std::lock_guard<std::mutex> lock(native_mutex_);
        left.swap(native_left_);right.swap(native_right_);
      }
      while(!left.empty() || !right.empty()){
        const bool l=right.empty() || (!left.empty() && stamp(left.front()->header.stamp)
                                      <=stamp(right.front()->header.stamp));
        auto &queue=l?left:right;
        auto image=queue.front();queue.pop_front();
        if(l) onLeft(image);else onRight(image);
      }
    });
