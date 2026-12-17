fn main() {
    if let Err(error) = simulator_manager::serve() {
        eprintln!("{error:#}");
        std::process::exit(1);
    }
}
