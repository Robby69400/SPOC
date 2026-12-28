FROM archlinux:latest

# Dépendances système et Python
RUN pacman -Sy --noconfirm && \
    pacman -S --noconfirm \
        base-devel \
        arm-none-eabi-newlib \
        git \
        python-pip \
        python-crcmod \
        curl \
        xz \
        tar && \
    pacman -Scc --noconfirm

# Installation de ARM GCC 13.2.1 (13.2.Rel1)
ENV ARM_GCC_VERSION=13.2.rel1
ENV ARM_GCC_DIR=/opt/arm-gnu-toolchain-13.2.Rel1-x86_64-arm-none-eabi

RUN curl -fL \
    https://armkeil.blob.core.windows.net/developer/Files/downloads/gnu/13.2.rel1/binrel/arm-gnu-toolchain-13.2.rel1-x86_64-arm-none-eabi.tar.xz \
    -o /tmp/arm-gcc.tar.xz && \
    mkdir -p /opt && \
    tar -xJf /tmp/arm-gcc.tar.xz -C /opt && \
    rm /tmp/arm-gcc.tar.xz

# Priorité à GCC 13.2 dans le PATH
ENV PATH="${ARM_GCC_DIR}/bin:${PATH}"

WORKDIR /app
COPY . .

# Vérification de la version utilisée
RUN arm-none-eabi-gcc --version

#RUN git submodule update --init --recursive
# RUN make && cp firmware* compiled-firmware/