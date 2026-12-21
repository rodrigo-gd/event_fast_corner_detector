/**
 * @file main.cpp
 * @brief User-space application for interfacing with the AXI DMA driver.
 *
 * This application opens the DMA device, configures it using IOCTLs, maps memory,
 * and launches multiple threads depending on the selected mode (camera/emulator).
 * It also synchronously waits for signals from the kernel module (e.g., on DMA interrupt)
 * to react to new data arrivals, and performs proper cleanup on termination.
 *
 * Usage:
 *   sudo ./corner_detector <camera | emulator>
 *
 * @author Rodrigo Gordillo Durán
 */

#include "main.hpp"

/** @cond DOXYGEN_IGNORE */

int dma_file_handler = 0;
int fin = 0;
char mode[10];

/** @endcond */

/**
 * @brief Signal handler (currently a stub).
 *
 * This function is registered for handling real-time and control signals such as
 * `SIGRTMIN`, `SIGINT`, `CORNER_PACK_RECEIVED`, and `EVENTS_PACK_RECEIVED`.
 *
 * @param signo Signal number.
 * @param info Pointer to signal info structure.
 * @param context Signal context (unused).
 */
void handler(int signo, siginfo_t *info, void *context){} // Synchronous


/**
 * @brief Entry point of the DMA application.
 *
 * Sets up the user-space interface to the AXI DMA kernel driver. Handles:
 * - Opening the DMA device file
 * - Sending IOCTLs to configure DMA buffers and transfers
 * - Mapping DMA memory into user space
 * - Launching threads to handle data production and consumption
 * - Receiving DMA completion interrupts via signals
 * - Cleanup of resources on exit
 *
 * @param argc Argument count.
 * @param argv Argument vector.
 *             Accepts one argument: `"camera"` or `"emulator"` to determine source.
 *
 * @return 0 on success, non-zero on failure.
 */
int main(int argc, char **argv) {

    /* Variables Variables and Constants */

    const char *dma_file_descriptor = "/dev/my-axi-dma-driver_00"; 

    int keep_running = 1;

    unsigned int tmp_i = 0, tmp_k = 0; 

    const unsigned int dma_nmb_buffers_mm2s = 1;
    const unsigned int dma_nmb_buffers_s2mm = 1; 

    volatile uint64_t *dma_s2mm_buffer_address[dma_nmb_buffers_s2mm];
    volatile uint64_t *dma_mm2s_buffer_address[dma_nmb_buffers_mm2s];

    unsigned int nmb_blocks_to_transfer = 1; 

    int ret_val = 0;
 
    pthread_t thrd_camera_driver_id, thrd_camera_emulator_id, thrd_server_events_id, thrd_server_corners_id; 

    thread_arg_camera_driver args_camera_driver;
    thread_arg_camera_emulator args_camera_emulator;
    thread_arg_server_events args_server_events;
    thread_arg_server_corners args_server_corners;

    char c = 0;

    std::string experiment_id;

    int line_count;
    char buffer[65];
    struct sigaction acc, sa;
    int sig;
    sigset_t sen; 
    siginfo_t info;

    /* SignalHandling Signal Handling Setup */

    /* Synchronous handling*/
    sigemptyset(&sen);
    sigaddset(&sen, SIGRTMIN);
    sigaddset(&sen, CORNER_PACK_RECEIVED);
    sigaddset(&sen, EVENTS_PACK_RECEIVED);
    sigaddset(&sen, SIGINT); // Stop the program when CTRL+C is received
    pthread_sigmask(SIG_BLOCK, &sen, nullptr);

    acc.sa_flags = SA_SIGINFO;  
    acc.sa_sigaction = handler;  
    sigemptyset(&acc.sa_mask);
    sigaction(SIGRTMIN, &acc, nullptr);
    sigaction(CORNER_PACK_RECEIVED, &acc, nullptr);
    sigaction(EVENTS_PACK_RECEIVED, &acc, nullptr);
    sigaction(SIGINT, &acc, nullptr);

    /*
     * ArgParsing Command-Line Argument Parsing
     * Parses mode selection: "camera" or "emulator"
     */

    if ( argc != 3 || (strcmp(argv[1],"camera") && strcmp(argv[1],"emulator")) ){
        std::cout << "Usage : sudo " << argv[0] << " <camera/emulator> <experiment_id> " << std::endl;
        return 0;
    }

    experiment_id = argv[2];
    
    strcpy(mode, argv[1]); 
        
    /*
     * NodeOpening Opends the node
     * Opens the file descriptor of the dma driver
     */

    std::cout << "user level: opening file handles to drivers...\n";
    dma_file_handler = open(dma_file_descriptor, O_RDWR); 
        
    if (dma_file_handler < 0) {
        std::cerr << "user level: " << dma_file_descriptor << " can not be opened.\n";
        exit(-1); 
    }
    usleep(10000); 

    /*
     *  DmaInit DMA Device Initialization
     *  Opens DMA node and configures transfer parameters.
     *
     * - Opens /dev/my-axi-dma-driver
     * - Sends IOCTLs for setting transfer sizes and allocating memory
     */

    std::cout << "user level: initializing dmas:...\n"; 
    
    std::cout << "user level: dma set transfer block size...\n"; 
    ret_val = ioctl(dma_file_handler, IOCTL_MY_DMA_SET_TRANSFER_BLOCK_SIZE, DRIVER_DMA_SIZE_OF_ONE_BUFFER);
    ret_val = ioctl(dma_file_handler, IOCTL_MY_DMA_SET_TX_TRANSFER_SIZE, DRIVER_DMA_TX_TRANSFER_SIZE);
    ret_val = ioctl(dma_file_handler, IOCTL_MY_DMA_SET_RX_TRANSFER_SIZE, DRIVER_DMA_RX_TRANSFER_SIZE);

    std::cout << "user level: dma set number of buffers for both mm2s and s2mm...\n"; 
    ret_val = ioctl(dma_file_handler, IOCTL_MY_DMA_SET_NUMBER_OF_BUFFERS_MM2S, dma_nmb_buffers_mm2s); 
    ret_val = ioctl(dma_file_handler, IOCTL_MY_DMA_SET_NUMBER_OF_BUFFERS_S2MM, dma_nmb_buffers_s2mm); 

    // for all three dmas do the coherent memory allocation 
    std::cout << "user level: dma allocate memory blocks...\n";     
    ret_val = ioctl(dma_file_handler, IOCTL_MY_DMA_ALLOCATE_COHERENT_MEMORY, 1);

    usleep(10000); 

    /*
     * MemoryMap Memory Mapping
     * Maps DMA buffers (S2MM and MM2S) into user-space.
     */

    std::cout << "user level: running mmap to gain access to all dma buffers...\n"; 
        
    // mmap for s2mm 
    ret_val = ioctl(dma_file_handler, IOCTL_MY_DMA_SET_S2MM_MMAP, 1); 
    
    for (tmp_i = 0; tmp_i < dma_nmb_buffers_s2mm; tmp_i++) {
        ret_val = ioctl(dma_file_handler, IOCLT_MY_DMA_SET_BUFFER_NO_MMAP, tmp_i); 
        
        dma_s2mm_buffer_address[tmp_i] = static_cast<volatile uint64_t*>(mmap(nullptr, getpagesize(), PROT_READ | PROT_WRITE, MAP_SHARED, dma_file_handler, 0));
    }
    
    // mmap for mm2s 
    ret_val = ioctl(dma_file_handler, IOCTL_MY_DMA_SET_S2MM_MMAP, 0); 
    ret_val = ioctl(dma_file_handler, IOCTL_MY_DMA_SET_MM2S_MMAP, 1); 
    
    for (tmp_i = 0; tmp_i < dma_nmb_buffers_mm2s; tmp_i++) {
        ret_val = ioctl(dma_file_handler, IOCLT_MY_DMA_SET_BUFFER_NO_MMAP, tmp_i); 

        dma_mm2s_buffer_address[tmp_i] = static_cast<volatile uint64_t*>(mmap(nullptr, getpagesize(), PROT_READ | PROT_WRITE, MAP_SHARED, dma_file_handler, 0)); 
    }
    ret_val = ioctl ( dma_file_handler, IOCTL_MY_DMA_SET_MM2S_MMAP, 0 ); 

    usleep ( 10000 ); 

    /*
     * DmaStart DMA Transfer Setup
     * Prepares and starts DMA data transfer.
     */

    std::cout << "user level: Reset DMA ...\n";
	ret_val = ioctl ( dma_file_handler, IOCTL_MY_DMA_RESET , 1 ); 

	std::cout << "user level: Setting number of block to transfer and receive ...\n";
	ret_val = ioctl ( dma_file_handler, IOCTL_MY_DMA_SET_NUMBER_OF_BLOCKS_TO_MM2S, nmb_blocks_to_transfer ) ;
	ret_val = ioctl ( dma_file_handler, IOCTL_MY_DMA_SET_NUMBER_OF_BLOCKS_TO_S2MM, nmb_blocks_to_transfer ) ;

    std::cout << "user level: start read operations ...\n";
	ret_val = ioctl ( dma_file_handler, IOCTL_MY_DMA_START_S2MM, 1 );

    /*
     * Threads Thread Creation
     * Launches application threads based on mode.
     *
     * - Camera/Emulator thread
     * - Server Events handler thread
     * - Server Corners handler thread
     */

    /*
     * Starts the camera driver thread for capturing data via DMA.
     */
    if (!strcmp(argv[1],"camera")){

        args_camera_driver.dma_src_buffer = dma_mm2s_buffer_address[0];
        
        if (pthread_create(&thrd_camera_driver_id, nullptr, thrd_camera_driver, (void *)&args_camera_driver) != 0) {
            perror("pthread_create tx");
            exit(EXIT_FAILURE);
        }
    }
    
    /*
     * Starts the camera emulator thread (simulates camera data).
     */
    else { // argv[1] == emulator

        args_camera_emulator.dma_src_buffer = dma_mm2s_buffer_address[0];
        if (pthread_create(&thrd_camera_emulator_id, nullptr, thrd_camera_emulator, (void *)&args_camera_emulator) != 0) {
            perror("pthread_create tx");
            exit(EXIT_FAILURE);
        }
    }
    
    args_server_events.dma_src_address = dma_mm2s_buffer_address[0];
    args_server_events.experiment_id = experiment_id;
    /*
     * Starts the server-side thread that handles events stream.
     */
    if (pthread_create(&thrd_server_events_id, nullptr, thrd_server_events, (void *)&args_server_events) != 0) {
        perror("pthread_create server events");
        exit(EXIT_FAILURE);
    }
    
    args_server_corners.dma_dest_address = dma_s2mm_buffer_address[0];
    args_server_corners.experiment_id = experiment_id;
    /*
     * Starts the server-side thread that handles corners (received via DMA).
     */
    if (pthread_create(&thrd_server_corners_id, nullptr, thrd_server_corners, (void *)&args_server_corners) != 0) {
        perror("pthread_create server corners");
        exit(EXIT_FAILURE);
    }

    /*
     * SignalLoop Signal Wait Loop
     * Waits for DMA interrupts (SIGRTMIN) and handles cleanup on SIGINT.
     */
    // We only wait this two signal in this thread
    sigemptyset(&sen); 
    sigaddset(&sen, SIGRTMIN);
    sigaddset(&sen, SIGINT); // Stop the program when CTRL+C is received

    while (keep_running) {

		ret_val = ioctl ( dma_file_handler, IOCTL_MY_DMA_START_S2MM, 1 );
        
        sig = sigwaitinfo(&sen, &info);

        if (sig == DMA_S2MM_IRQ) {
            kill (getpid(), CORNER_PACK_RECEIVED);
        } 

        else if (sig == SIGINT){
            pthread_cancel(thrd_server_events_id);
            pthread_cancel(thrd_server_corners_id);
            if(!strcmp(mode, "camera")) pthread_cancel(thrd_camera_driver_id);
            else pthread_cancel(thrd_camera_emulator_id);
            keep_running = 0;
        }
        else {
            std::cerr << "unexpected signal was received in main thread\n";
        }
    }

    /*
     * ThreadJoin Thread Join and Shutdown
     * Joins worker threads and prints completion messages.
     */

    pthread_join(thrd_server_events_id, nullptr);
    std::cout << "server events thread joined\n";
    pthread_join(thrd_server_corners_id, nullptr);
    std::cout << "server corners thread joined\n";
    if(!strcmp(mode, "camera")) pthread_join(thrd_camera_driver_id, nullptr);
    else pthread_join(thrd_camera_emulator_id, nullptr);
    std::cout << "camera thread joined\n";

    usleep ( 300000 );
    ret_val = ioctl ( dma_file_handler, IOCTL_MY_DMA_DUMP_REGS, 1); 

    /*
     * Cleanup Cleanup and Exit
     * Releases memory, resets DMA, and exits cleanly.
     */

	ret_val = ioctl ( dma_file_handler, IOCTL_MY_DMA_RELEASE_COHERENT_MEMORY, 1 ); 

	usleep ( 10000 ); 

	std::cout << "Finished application\n";

    return 0; 
}
