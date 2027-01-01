  // ODE/Gazebo-independent Karto scoring. In one y row the coarse x
  // search is normally a stride-2 walk through the *same* byte grid.
  // Check the actual rounded indices before exploiting this layout.
  std::vector<kt_int32s> indices;
  indices.reserve(size_x);
  for (const auto x : m_xPoses) {
    auto cell=m_pCorrelationGrid->WorldToGrid(
      Vector2<kt_double>(m_rSearchCenter.GetX()+x,newPositionY));
    indices.push_back(m_pCorrelationGrid->GridIndex(cell));
  }
  bool dense=size_x>=8;
  for (size_t column=1;column<size_x;++column) {
    dense &= indices[column]==indices.front()+2*static_cast<int>(column);
  }
  const auto grid=m_pCorrelationGrid->GetDataPointer();
  const auto size=m_pCorrelationGrid->GetDataSize();
  std::vector<double> row;
  if (dense) {
    row.resize(size_x*m_nAngles);
    // The grid has uint8 values. A uint32 number of points times 255 fits
    // in an integer and is exactly representable in double, in any order.
    std::vector<uint64_t> sums(size_x);
    for (kt_int32u a=0; a<m_nAngles; ++a) {
      const auto lookup=m_pGridLookup->GetLookupArray(a);
      const auto n=lookup->GetSize();
      const auto offsets=lookup->GetArrayPointer();
      std::fill(sums.begin(),sums.end(),0);
      for (kt_int32u i=0;i<n;++i) {
        if (offsets[i]==INVALID_SCAN) {
          continue;
        }
        const int64_t start=int64_t(indices[0])+offsets[i];
        if (start>=0 && start+2*(size_x-1)<size) {
          const auto data=grid+start;
          for (kt_int32u x=0;x<size_x;++x) {
            sums[x]+=data[2*x];
          }
        } else {
          // A ray on the boundary can be valid for only some x poses.
          for (kt_int32u x=0;x<size_x;++x) {
            const int64_t index=start+2*x;
            if (index>=0 && index<size) {
              sums[x]+=grid[index];
            }
          }
        }
      }
      for (kt_int32u x=0;x<size_x;++x) {
        const double score=n ? double(sums[x])/(n*GridStates_Occupied) : 0.;
        row[x*m_nAngles+a]=score;
        if (check_karto && score!=GetResponse(a,indices[x])) {
          throw std::runtime_error("06b: correlation mismatch");
        }
      }
    }
  }
