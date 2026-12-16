FROM nero-inspection-field:humble
USER root
# Camera-only geometry from the selected nero_detect_robot revision.
ARG source=https://raw.githubusercontent.com/jinijn6734/nero_detect_robot/d8e37c419c78e776a3bea874e80193c62d1b6efb/src/robot1/robot1
ADD ${source}/center.py /opt/shape_geometry/robot1/center.py
ADD ${source}/support_plane.py /opt/shape_geometry/robot1/support_plane.py
ADD ${source}/paths.py /opt/shape_geometry/robot1/paths.py
ADD ${source}/taxonomy.py /opt/shape_geometry/robot1/taxonomy.py
RUN chmod 644 /opt/shape_geometry/robot1/*.py && \
    python3 -m pip install --disable-pip-version-check --no-cache-dir 'numpy==1.24.4' 'onnxruntime==1.20.1'
ENV PYTHONPATH=/opt/shape_geometry:/opt/nero/python
USER ros
