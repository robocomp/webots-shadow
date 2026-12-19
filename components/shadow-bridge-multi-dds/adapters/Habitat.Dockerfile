FROM mambaorg/micromamba:2.3.2
USER root
RUN apt-get update && apt-get install -y --no-install-recommends libgl1 libegl1 libglib2.0-0 libx11-6 libxext6 \
    && apt-get clean
RUN micromamba create -y -p /opt/habitat -c aihabitat -c conda-forge \
    python=3.9 habitat-sim=0.3.3 headless withbullet 'numpy<2' \
    && micromamba clean -a -y
USER $MAMBA_USER
