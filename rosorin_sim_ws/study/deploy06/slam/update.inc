  // Visualization requests and pose-graph loads share the same ordered map
  // producer. Neither the scan callback nor TF publishing needs this mutex.
  boost::mutex::scoped_lock producer(map_builder_mutex_);
  using projection::Clock;
  using projection::microseconds;
  const auto request = Clock::now();
  boost::mutex::scoped_lock lock(smapper_mutex_);
  const auto acquired = Clock::now();
  auto image = projection::Snapshot::capture(
    smapper_->getMapper()->GetAllProcessedScans(), resolution_);
  if (!image) {
    return false;
  }
  auto message = std::make_unique<nav_msgs::msg::OccupancyGrid>();
  message->header.frame_id = map_frame_;
  message->info.resolution = resolution_;
  message->info.origin.orientation.w = 1.;
  {
    boost::mutex::scoped_lock observation_lock(map_to_odom_mutex_);
    message->header.stamp = scan_header.stamp;
  }
  message->info.map_load_time = integrated_stamp_;
  const auto copied = Clock::now();
  // Qualification only. Compare two builds of *this* immutable graph state.
  std::unique_ptr<projection::Snapshot> reference;
  if (std::getenv("ROSORIN_CHECK_GRID")) {
    reference = projection::Snapshot::reference(
      smapper_->getMapper()->GetAllProcessedScans(), resolution_);
  }
  lock.unlock();
  const auto released = Clock::now();
  image->rasterize();
  if (reference && !image->same(*reference)) {
    throw std::runtime_error("Karto snapshot differed from native grid or hit/pass counts");
  }
  vis_utils::toNavMap(image.get(), *message);
  const auto built = Clock::now();
  // Map service clients see a single finished grid; keep both *capture*
  // timestamps even if newer scans arrived while this grid was computed.
  lock.lock();
  map_.map = *message;
  const auto max_wait = scan_wait_us_, max_work = scan_work_us_;
  scan_wait_us_ = scan_work_us_ = 0;
  lock.unlock();
  auto info = std::make_unique<nav_msgs::msg::MapMetaData>(message->info);
  const auto observation = rclcpp::Time(message->header.stamp).nanoseconds();
  const auto integrated = rclcpp::Time(message->info.map_load_time).nanoseconds();
  sst_->publish(std::move(message));
  sstm_->publish(std::move(info));
  RCLCPP_INFO(get_logger(),
    "ROSOrinSnapshot06 scans=%zu observation=%ld integrated=%ld check=%d wait_us=%ld capture_us=%ld native_us=%ld raster_us=%ld commit_us=%ld scan_wait_us=%ld scan_work_us=%ld",
    image->count(), long(observation), long(integrated), int(bool(reference)),
    microseconds(request,acquired), microseconds(acquired,copied),
    microseconds(copied,released), microseconds(released,built),
    microseconds(built,Clock::now()), max_wait, max_work);
  return true;
