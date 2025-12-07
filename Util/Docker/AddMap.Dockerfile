FROM carla_dist:carla_0.9.15_tum
COPY ./map_package/*.tar.gz ./Import/
RUN ./ImportAssets.sh
#RUN rm ./Import/*.tar.gz
CMD /bin/bash CarlaUE4.sh
